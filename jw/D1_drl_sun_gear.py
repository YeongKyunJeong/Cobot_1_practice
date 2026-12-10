# D1_drl_sun_gear.py
# gear_practice_v2.drl 의 ROS 2 Python 버전.
#   1) 주변 기어 3개(a, b, c)를 집어서 Y -300 mm 위치에 그대로 내려놓음
#   2) 중앙(sun) 기어는 순응제어로 내리다 접촉하면, Z 방향으로 누르며 회전시켜 맞물림 정렬
# 모든 좌표는 Base 좌표계 기준.
#
# 실행: ros2 run <패키지> <실행이름>  (bringup 이 먼저 떠 있어야 함)
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
VELJ, ACCJ = 30, 30    # movej 속도 (deg/s, deg/s^2)
VELX, ACCX = 50, 50    # movel 기본 속도 (mm/s, mm/s^2). DART 태스크에서 쓰던 속도로 맞출 것

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

# ===== 티치 좌표: DART 의 Global 변수 값을 그대로 옮겨 적기 =====
HOME_J = [0.0, 0.0, 90.0, 0.0, 90.0, 180.0]                          # System_home_position
PICK_A = [449.27, 208.7, 65.73, 111.47, -179.55, -68.93]           # Global_pick_position_a
PICK_B = [455.98, 103.59, 65.49, 100.09, -179.02, -80.12]          # Global_pick_position_b
PICK_C = [361.23, 151.13, 65.5, 135.09, -177.23, -45.82]           # Global_pick_position_c
PICK_CENTER = [422.06, 153.27, 67.03, 173.87, -179.02, -6.89]      # Global_pick_position   중앙(sun) 기어

# ===== 파라미터 =====
PLACE_OFFSET_Y = -300.0  # 놓는 위치 = 집는 위치 Y + 이 값
PLACE_Z = 75.0           # 놓는 높이 (중앙 기어는 이 Z 가 안착 높이)
CLEAR = 100.0            # 이동 높이 = 집기/놓기 Z + 이 값
CENTER_ENTRY_Z = 90.0    # 중앙 기어 순응제어 시작 높이
SEAT_TOL = 0.5           # 안착 판정 Z 허용 범위 (±mm)
CONTACT_FORCE = 15.0     # 접촉 판정 힘 (N)
PRESS_FORCE = 15.0       # 정렬 중 아래로 누르는 힘 (N)
DROP_FORCE = 10.0        # 정렬 중 힘이 이 값 이하로 떨어지면 맞물림으로 판단 (N)
PRESS_TIMEOUT = 24.0     # 정렬 최대 시간 (s)
POLL = 0.02              # 이동 중 조건 확인 간격 (s)

dr = None              # main() 에서 DSR_ROBOT2 모듈로 채움 (node 생성 뒤에만 import 가능)
node = None
log = None
stop_client = None
MoveStop = None


# ---------------------------------------------------------------- 기본 동작
def grip():
    dr.set_digital_output(1, 0)
    dr.set_digital_output(2, 1)
    dr.wait(1.0)


def release():
    dr.set_digital_output(2, 0)
    dr.set_digital_output(1, 1)
    dr.wait(1.0)


def at_z(pose, z):
    return dr.posx(pose[0], pose[1], z, pose[3], pose[4], pose[5])


def move_linear(pose, vel=VELX, acc=ACCX):
    dr.movel(pose, vel=vel, acc=acc, ref=dr.DR_BASE)


# ---------------------------------------------------------------- 측정 / 조건
# 주의: Python DSR_ROBOT2 의 check_*_condition 은 조건 만족 시 0, 아니면 -1 을 돌려준다.
#       (DRL 은 True/False) 그대로 if 에 넣으면 판정이 뒤집히므로 반드시 == 0 으로 비교.
def force_over(threshold):
    return dr.check_force_condition(dr.DR_AXIS_Z, min=threshold, ref=dr.DR_BASE) == 0


def force_at_or_below(threshold):
    return dr.check_force_condition(dr.DR_AXIS_Z, max=threshold, ref=dr.DR_BASE) == 0


def z_at_or_below(z):
    return dr.check_position_condition(dr.DR_AXIS_Z, max=z, ref=dr.DR_BASE) == 0


def seated(seat_z):
    return dr.check_position_condition(
        dr.DR_AXIS_Z, min=seat_z - SEAT_TOL, max=seat_z + SEAT_TOL, ref=dr.DR_BASE) == 0


def cur_z():
    return dr.get_current_posx(dr.DR_BASE)[0][2]


def cur_fz():
    return abs(dr.get_tool_force(dr.DR_BASE)[2])


def zf():
    """로그용: 현재 Z 와 |Fz|"""
    return f"Z={cur_z():7.2f} mm  |Fz|={cur_fz():5.1f} N"


def quick_stop():
    """DRL stop(DR_QSTOP). Python DSR_ROBOT2 에는 stop() 이 없어 서비스를 직접 호출."""
    req = MoveStop.Request()
    req.stop_mode = dr.DR_QSTOP
    future = stop_client.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
    if not (future.done() and future.result() and future.result().success):
        raise RuntimeError("quick stop failed")


def stop_if_moving():
    if dr.check_motion() != 0:
        quick_stop()
    dr.mwait(0)


# ---------------------------------------------------------------- 중앙 기어
def lower_center_until_contact(target):
    """안착 높이까지 천천히 내려감. (안착 여부, 접촉 여부) 를 돌려줌."""
    seat_z = target[2]
    if seated(seat_z):
        return True, False
    if force_over(CONTACT_FORCE):
        return False, True

    dr.amovel(target, vel=5.0, acc=10.0, ref=dr.DR_BASE)
    contact = False
    while dr.check_motion() != 0:
        contact = force_over(CONTACT_FORCE)
        if contact or seated(seat_z):
            break
        time.sleep(POLL)
    stop_if_moving()

    return seated(seat_z), contact or force_over(CONTACT_FORCE)


def press_and_align_center(seat_z):
    """Z 로 누르면서 Base Z 축 기준 ±10° 왕복 회전. 힘이 빠지면(맞물림) 안착으로 판단."""
    if z_at_or_below(seat_z + SEAT_TOL):
        return seated(seat_z)

    dr.set_desired_force([0, 0, -PRESS_FORCE, 0, 0, 0], dir=[0, 0, 1, 0, 0, 0],
                         time=0.3, mod=dr.DR_FC_MOD_ABS)
    force_dropped = False
    try:
        dr.amove_periodic(amp=[0, 0, 0, 0, 0, 10.0], period=4.0,
                          atime=1.0, repeat=5, ref=dr.DR_BASE)
        was_above = False
        deadline = time.time() + PRESS_TIMEOUT
        while time.time() < deadline and dr.check_motion() != 0:
            if z_at_or_below(seat_z - SEAT_TOL):  # 안착 높이보다 더 내려가면 비정상 → 중단
                break
            below = force_at_or_below(DROP_FORCE)
            if was_above and below:
                force_dropped = True
                break
            was_above = not below
            time.sleep(POLL)
        stop_if_moving()
    finally:
        dr.release_force()

    return force_dropped and not z_at_or_below(seat_z - SEAT_TOL)


def place_center_gear(target):
    tag = "[중앙 기어]"
    seat_z = target[2]
    entry = at_z(target, CENTER_ENTRY_Z)
    move_linear(entry)

    dr.set_ref_coord(dr.DR_BASE)
    dr.task_compliance_ctrl([3000, 3000, 1500, 200, 200, 200], time=0.5)
    dr.wait(0.5)

    log(f"{tag} 하강 시작: 안착 목표 Z={seat_z:.2f}±{SEAT_TOL}")
    is_seated, contact = lower_center_until_contact(target)
    if is_seated:
        log(f"{tag} 바로 안착  {zf()}")
    elif contact:
        log(f"{tag} 접촉 → 누르며 회전 정렬  {zf()}")
        is_seated = press_and_align_center(seat_z)
        log(f"{tag} 정렬 {'성공' if is_seated else '실패'}  {zf()}")
    else:
        log(f"{tag} 접촉/안착 모두 아님  {zf()}")

    if is_seated:
        release()
    else:
        log(f"{tag} 놓기 조건 불충족 → 기어 쥔 채 복귀")

    move_linear(entry, vel=5.0, acc=10.0)
    dr.release_compliance_ctrl()
    return is_seated


# ---------------------------------------------------------------- 기어 옮기기
def transfer_gear(pick, center=False):
    x, y, z, a, b, c = pick
    target = dr.posx(x, y + PLACE_OFFSET_Y, PLACE_Z, a, b, c)
    transfer_z = max(z, PLACE_Z) + CLEAR

    move_linear(at_z(pick, z + CLEAR))
    move_linear(dr.posx(*pick))
    grip()

    move_linear(at_z(pick, transfer_z))
    target_above = at_z(target, transfer_z)
    move_linear(target_above)

    if center:
        if not place_center_gear(target):
            return False
    else:
        move_linear(target)
        release()

    move_linear(target_above)
    return True


def run():
    home = dr.posj(*HOME_J)
    dr.movej(home, vel=VELJ, acc=ACCJ)
    release()

    for pick in (PICK_A, PICK_B, PICK_C):
        transfer_gear(pick)

    if transfer_gear(PICK_CENTER, center=True):
        dr.movej(home, vel=VELJ, acc=ACCJ)
        log("완료")


def main(args=None):
    global dr, node, log, stop_client, MoveStop

    # Ctrl+C 때 rclpy 가 먼저 종료되지 않게 해서, 비동기 이동 중이어도 정지 명령을 보낼 수 있게 함
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("sun_gear", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    log = node.get_logger().info

    try:
        import DSR_ROBOT2  # posx, posj, DR_* 상수도 이 모듈에 함께 들어 있음
        from dsr_msgs2.srv import MoveStop as _MoveStop
    except ImportError as e:
        node.get_logger().error(f"Error importing DSR_ROBOT2 : {e}")
        return

    dr = DSR_ROBOT2
    MoveStop = _MoveStop
    stop_client = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")

    if None in (HOME_J, PICK_A, PICK_B, PICK_C, PICK_CENTER):
        node.get_logger().error("HOME_J / PICK_A~C / PICK_CENTER 티치 좌표를 먼저 채우세요")
        node.destroy_node()
        rclpy.shutdown()
        return

    # DSR_ROBOT2 는 서비스 준비 여부를 확인하지 않고 바로 요청하므로, 준비될 때까지 먼저 기다린다.
    for client in (
        dr._ros2_set_current_tool, dr._ros2_set_current_tcp,
        dr._ros2_set_digital_output, dr._ros2_movej, dr._ros2_movel,
        dr._ros2_check_motion, dr._ros2_move_wait, dr._ros2_set_ref_coord,
        dr._ros2_task_compliance_ctrl, dr._ros2_release_compliance_ctrl,
        dr._ros2_set_desired_force, dr._ros2_release_force, dr._ros2_move_periodic,
        dr._ros2_check_force_condition, dr._ros2_check_position_condition,
        dr._ros2_get_current_posx, dr._ros2_get_tool_force, stop_client,
    ):
        while not client.wait_for_service(timeout_sec=1.0):
            log(f"Waiting for service {client.srv_name} ...")

    dr.set_tool("Tool Weight")
    dr.set_tcp("GripperDA_v1")

    try:
        run()

    except KeyboardInterrupt:
        log("Program Stopped")

    except Exception as e:
        node.get_logger().error(f"Robot Error: {e}")

    finally:
        # 이동 중이면 멈추고 힘/순응제어 해제. 기어를 쥐고 있을 수 있으므로 자동 home 복귀는 하지 않음.
        try:
            stop_if_moving()
            dr.release_force()
            dr.release_compliance_ctrl()
        except Exception as e:
            node.get_logger().error(f"Cleanup failed: {e}")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
