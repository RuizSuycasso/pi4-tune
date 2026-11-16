"""
Tai file ULog tu the SD cua PX4 ve Pi qua MAVLink (LOG_REQUEST_LIST / LOG_REQUEST_DATA).

ULog la ban ghi cac uORB topic do logger cua PX4 tao ra; day la du lieu dau vao cua pi_tune.py.
Chi goi khi UAV da disarm.
"""
import os
import queue
import time

CHUNK = 90                                   # so byte du lieu trong 1 ban tin LOG_DATA
ULOG_MAGIC = b"ULog\x01\x12\x35"


class LogError(RuntimeError):
    pass


class Cancelled(Exception):
    pass


def list_logs(link, retries=3):
    """Danh sach log tren the SD: [{'id', 'size', 'time_utc'}], sap theo id."""
    with link.listen("LOG_ENTRY") as q:
        entries = {}
        for _ in range(retries):
            link.send("log_request_list", link.tsys, link.tcomp, 0, 0xFFFF)
            timeout = 6.0                                        # PX4 phai quet the SD truoc khi tra loi
            while True:
                try:
                    m = q.get(timeout=timeout)
                except queue.Empty:
                    break
                timeout = 1.5
                if m.num_logs == 0:
                    return []
                entries[m.id] = {"id": m.id, "size": m.size, "time_utc": m.time_utc}
                if len(entries) >= m.num_logs:
                    return [entries[k] for k in sorted(entries)]
    if entries:
        raise LogError(f"Danh sach log khong day du ({len(entries)} muc)")
    raise LogError("PX4 khong tra loi yeu cau danh sach log (kiem tra the SD va MAV_1_MODE)")


def pick_new(entries, known):
    """Log vua bay xong: muc khong co trong danh sach chup truoc chuyen bay; neu khong ro thi lay muc moi nhat."""
    if not entries:
        return None
    if known is not None:
        fresh = [e for e in entries if (e["time_utc"], e["size"]) not in known]
        if len(fresh) == 1:
            return fresh[0]
        if fresh:
            entries = fresh
    return max(entries, key=lambda e: (e["time_utc"], e["id"]))


def download(link, entry, path, progress=None, cancel=None):
    """Tai 1 log ve `path`. Goi mat duoc yeu cau lai theo tung khoang trong. progress(da_tai, tong)."""
    log_id, size = entry["id"], entry["size"]
    if size <= 0:
        raise LogError("Log rong")
    n = -(-size // CHUNK)
    have = bytearray(n)
    got = idle = first = 0
    part = path + ".part"
    try:
        with open(part, "wb") as f, link.listen("LOG_DATA") as q:
            f.truncate(size)
            while got < n:
                first = have.find(0, first)
                end = have.find(1, first)
                end = n if end < 0 else end
                link.send("log_request_data", link.tsys, link.tcomp, log_id, first * CHUNK, (end - first) * CHUNK)
                progressed = False
                while True:
                    if cancel is not None and cancel.is_set():
                        raise Cancelled()
                    try:
                        m = q.get(timeout=1.0)
                    except queue.Empty:
                        break
                    if m.id != log_id or m.ofs % CHUNK or m.ofs >= size:
                        continue
                    i = m.ofs // CHUNK
                    want = min(CHUNK, size - m.ofs)
                    if m.count < want:
                        continue
                    if not have[i]:
                        f.seek(m.ofs)
                        f.write(bytes(m.data[:want]))
                        have[i] = 1
                        got += 1
                        progressed = True
                        if progress is not None and (got % 64 == 0 or got == n):
                            progress(min(got * CHUNK, size), size)
                    if got == n or i >= end - 1:
                        break
                idle = 0 if progressed else idle + 1
                if idle >= 8:
                    raise LogError(f"PX4 ngung gui du lieu log tai {got * CHUNK}/{size} byte")
        with open(part, "rb") as f:
            if f.read(len(ULOG_MAGIC)) != ULOG_MAGIC:
                raise LogError("File tai ve khong phai ULog hop le")
        os.replace(part, path)
    finally:
        try:
            link.send("log_request_end", link.tsys, link.tcomp)
        except Exception:
            pass
        if os.path.exists(part):
            os.remove(part)
    return path


def local_name(entry):
    stamp = time.strftime("%Y%m%d_%H%M%S", time.gmtime(entry["time_utc"])) if entry["time_utc"] else "khong_ro_gio"
    return f"log_{entry['id']:03d}_{stamp}_{entry['size']}.ulg"
