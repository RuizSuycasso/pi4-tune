
from pymavlink import mavutil
import time
import math

# ============================================
# 1. CONFIGURATION
# ============================================

UART_PORT = "/dev/serial0"
BAUD_RATE = 57600

TAKEOFF_ALTITUDE = 5.0

# Point B relative to takeoff position (meters)
B_X = 5.0
B_Y = 0.0

SETPOINT_RATE = 10.0
POSITION_TOLERANCE = 0.35

TAKEOFF_TIMEOUT = 60
MISSION_TIMEOUT = 90


# ============================================
# 2. CONNECT TO PX4
# ============================================

print("Connecting to PX4...")

vehicle = mavutil.mavlink_connection(
    UART_PORT,
    baud=BAUD_RATE
)

heartbeat = vehicle.wait_heartbeat(timeout=10)

if heartbeat is None:
    raise RuntimeError("PX4 heartbeat timeout")

if heartbeat.autopilot != mavutil.mavlink.MAV_AUTOPILOT_PX4:
    raise RuntimeError("Connected autopilot is not PX4")

print("Connected to PX4")


# ============================================
# 3. POSITION SETPOINT FUNCTION
# ============================================

TYPE_MASK = (
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)


def send_position_setpoint(x, y, z):

    vehicle.mav.set_position_target_local_ned_send(

        int(time.monotonic() * 1000) & 0xFFFFFFFF,

        vehicle.target_system,
        vehicle.target_component,

        mavutil.mavlink.MAV_FRAME_LOCAL_NED,

        TYPE_MASK,

        x, y, z,

        0.0, 0.0, 0.0,
        0.0, 0.0, 0.0,

        0.0,
        0.0
    )


# ============================================
# 4. READ LOCAL POSITION
# ============================================

def get_local_position(timeout=10):

    start = time.monotonic()

    while time.monotonic() - start < timeout:

        msg = vehicle.recv_match(
            type="LOCAL_POSITION_NED",
            blocking=True,
            timeout=1
        )

        if msg is not None:

            values = [msg.x, msg.y, msg.z]

            if all(math.isfinite(v) for v in values):
                return msg.x, msg.y, msg.z

    raise RuntimeError("No valid LOCAL_POSITION_NED")


# ============================================
# 5. WAIT FOR FLIGHT MODE
# ============================================

def wait_for_mode(mode_name, timeout=10, setpoint=None):

    start = time.monotonic()

    while time.monotonic() - start < timeout:

        if setpoint is not None:
            send_position_setpoint(*setpoint)

        msg = vehicle.recv_match(
            type="HEARTBEAT",
            blocking=True,
            timeout=0.1
        )

        if msg is not None and vehicle.flightmode == mode_name:
            return True

    return False


# ============================================
# 6. ARM VEHICLE
# ============================================

def arm_vehicle(setpoint):

    print("Arming vehicle...")

    vehicle.mav.command_long_send(
        vehicle.target_system,
        vehicle.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1,
        0, 0, 0, 0, 0, 0
    )

    start = time.monotonic()

    while time.monotonic() - start < 10:

        send_position_setpoint(*setpoint)

        msg = vehicle.recv_match(
            type="HEARTBEAT",
            blocking=True,
            timeout=0.1
        )

        if msg is not None and vehicle.motors_armed():
            print("Vehicle ARMED")
            return True

    raise RuntimeError("ARM failed")


# ============================================
# 7. MOVE TO TARGET POSITION
# ============================================

def move_to_position(target, timeout):

    print("Moving to:", target)

    start = time.monotonic()
    interval = 1.0 / SETPOINT_RATE

    while time.monotonic() - start < timeout:

        send_position_setpoint(*target)

        msg = vehicle.recv_match(
            type="LOCAL_POSITION_NED",
            blocking=True,
            timeout=interval
        )

        if msg is None:
            continue

        dx = target[0] - msg.x
        dy = target[1] - msg.y
        dz = target[2] - msg.z

        error = math.sqrt(dx**2 + dy**2 + dz**2)

        print(
            f"Position: "
            f"X={msg.x:.2f}, "
            f"Y={msg.y:.2f}, "
            f"Z={msg.z:.2f}, "
            f"Error={error:.2f} m"
        )

        if error < POSITION_TOLERANCE:
            print("Target reached!")
            return True

    raise TimeoutError("Position target timeout")


# ============================================
# 8. LAND AT POINT B
# ============================================

def land_vehicle():

    print("Requesting AUTO.LAND...")

    modes = vehicle.mode_mapping()

    land_mode = next(
        (
            name for name in modes
            if name.upper() in ("AUTO.LAND", "AUTO_LAND")
        ),
        None
    )

    if land_mode is None:
        raise RuntimeError("AUTO.LAND mode not found")

    vehicle.set_mode(land_mode)

    if not wait_for_mode(land_mode, timeout=10):
        raise RuntimeError("Cannot enter AUTO.LAND")

    print("AUTO.LAND active")

    start = time.monotonic()

    while time.monotonic() - start < 120:

        msg = vehicle.recv_match(
            type="HEARTBEAT",
            blocking=True,
            timeout=1
        )

        if msg is not None and not vehicle.motors_armed():
            print("Landing completed")
            return

    raise TimeoutError("Landing timeout")


# ============================================
# 9. MAIN MISSION
# ============================================

try:

    print("\n========== START MISSION ==========")

    # Read initial position
    x0, y0, z0 = get_local_position()

    print("Initial position:", x0, y0, z0)

    # Takeoff target
    takeoff_target = (
        x0,
        y0,
        z0 - TAKEOFF_ALTITUDE
    )

    # Point B
    point_b = (
        x0 + B_X,
        y0 + B_Y,
        z0 - TAKEOFF_ALTITUDE
    )

    # Pre-stream setpoints for 2 seconds
    print("Pre-streaming setpoints...")

    for _ in range(20):
        send_position_setpoint(*takeoff_target)
        time.sleep(0.1)

    # Enter OFFBOARD
    print("Requesting OFFBOARD mode...")

    vehicle.set_mode("OFFBOARD")

    if not wait_for_mode(
        "OFFBOARD",
        timeout=10,
        setpoint=takeoff_target
    ):
        raise RuntimeError("Cannot enter OFFBOARD")

    # Arm
    arm_vehicle(takeoff_target)

    # Step 1: Takeoff
    print("\nSTEP 1: TAKEOFF TO 5 METERS")

    move_to_position(
        takeoff_target,
        TAKEOFF_TIMEOUT
    )

    # Step 2: Fly to B
    print("\nSTEP 2: FLY TO POINT B")

    move_to_position(
        point_b,
        MISSION_TIMEOUT
    )

    # Step 3: Land
    print("\nSTEP 3: LAND AT POINT B")

    land_vehicle()

    print("\nMISSION COMPLETED!")

except KeyboardInterrupt:

    print("Mission interrupted")

except Exception as e:

    print("MISSION ERROR:", e)

    try:
        if vehicle.motors_armed():
            land_vehicle()
    except Exception as land_error:
        print("Landing request failed:", land_error)

finally:

    vehicle.close()
    print("MAVLink connection closed")
