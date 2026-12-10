# D1_drl_block_pick_n_place.py
# block_practice.drl 의 ROS 2 Python 버전.
#   1) 시작 보드 3x3 블록 위를 순응제어로 눌러 보며 블록 윗면 Z 를 측정
#   2) 높이 순으로 정렬해 도착 보드 3x3 에 옮겨 놓음 (낮은 블록부터)
# 모든 좌표는 Base 좌표계 기준. 그리드 오프셋은 +X(행), +Y(열) 방향.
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
HOME_J = [0.0, 0.0, 90.0, 0.0, 90.0, 180.0]                      # System_home_position
PICK_ORIGIN = [396.07, 53.59, 92.59, 59.08, -179.57, -121.76]     # Global_pick_position    시작 보드 그리드 모서리
RELEASE_ORIGIN = [396.73, -145.69, 92.71, 106.66, -179.2, -72.84] # Global_release_position 도착 보드 그리드 모서리

# ===== 파라미터 =====
GRID_PITCH = 51.0      # 블록 간격 (mm)
PROBE_MIN_Z = 60.0     # 측정 하강 최저 Z (mm). 여기까지 내려가도 접촉 없으면 중단
CONTACT_FORCE = 15.0   # 접촉 판정 힘 (N)
TRANSFER_CLEAR = 100.0 # 이동 높이 = 두 보드 중 높은 Z + 이 값
PICK_DEPTH = 20.0      # 블록 윗면에서 이만큼 내려가서 집기 (mm)
PLACE_ATTEMPTS = 4
POLL = 0.02            # 이동 중 조건 확인 간격 (s)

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


def grid_pose(origin, row, column):
    x, y, z, a, b, c = origin
    return dr.posx(x + row * GRID_PITCH, y + column * GRID_PITCH, z, a, b, c)


def move_linear(pose, vel=VELX, acc=ACCX):
    dr.movel(pose, vel=vel, acc=acc, ref=dr.DR_BASE)


# ---------------------------------------------------------------- 측정 / 조건
# 주의: Python DSR_ROBOT2 의 check_*_condition 은 조건 만족 시 0, 아니면 -1 을 돌려준다.
#       (DRL 은 True/False) 그대로 if 에 넣으면 판정이 뒤집히므로 반드시 == 0 으로 비교.
def force_over(threshold):
    return dr.check_force_condition(dr.DR_AXIS_Z, min=threshold, ref=dr.DR_BASE) == 0


def z_at_or_below(z):
    return dr.check_position_condition(dr.DR_AXIS_Z, max=z, ref=dr.DR_BASE) == 0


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


def start_compliance():
    dr.set_ref_coord(dr.DR_BASE)
    # Base Z 를 부드럽게 하고, 강성 변화가 끝난 뒤 하강
    dr.task_compliance_ctrl([3000, 3000, 1500, 200, 200, 200], time=0.5)
    dr.wait(0.5)


# ---------------------------------------------------------------- 1) 블록 높이 측정
def descend_until_contact(pose, end_z):
    """end_z 까지 내려가다 접촉하면 정지. 접촉했으면 True."""
    dr.amovel(at_z(pose, end_z), vel=20.0, acc=20.0, ref=dr.DR_BASE)
    contact = False
    while dr.check_motion() != 0:
        if z_at_or_below(end_z):
            break
        if force_over(CONTACT_FORCE):
            contact = True
            break
        time.sleep(POLL)
    stop_if_moving()
    return contact


def measure_top(tag, pose, transfer_z):
    """블록 윗면 Z 를 돌려줌. 측정 실패면 None."""
    start_z = pose[2] + 5.0
    if start_z <= PROBE_MIN_Z:
        log(f"{tag} 시작 Z={start_z:.1f} 가 하한 {PROBE_MIN_Z} 이하 → 중단")
        return None

    approach = at_z(pose, transfer_z)
    move_linear(approach)
    if force_over(CONTACT_FORCE):
        log(f"{tag} 이동 높이에서 이미 힘 감지 ({zf()}) → 중단")
        return None

    start_compliance()
    move_linear(at_z(pose, start_z))

    contact_z = None
    if z_at_or_below(PROBE_MIN_Z):
        pass
    elif force_over(CONTACT_FORCE):
        contact_z = cur_z()
    elif descend_until_contact(pose, PROBE_MIN_Z) and not z_at_or_below(PROBE_MIN_Z):
        contact_z = cur_z()

    if contact_z is None:
        log(f"{tag} 접촉 없음 (하한 Z={PROBE_MIN_Z} 도달)  {zf()}")
    else:
        log(f"{tag} 접촉  Z={contact_z:7.2f} mm  |Fz|={cur_fz():5.1f} N")

    move_linear(approach)
    dr.release_compliance_ctrl()
    return contact_z


# ---------------------------------------------------------------- 2) 옮겨 놓기
def lower_to_release_height(target, place_z):
    """place_z 로 천천히 내려가며 place_z+5 이하에 도달하면 정지. 도달했으면 True."""
    release_max_z = place_z + 5.0
    dr.amovel(at_z(target, place_z), vel=5.0, acc=10.0, ref=dr.DR_BASE)
    while dr.check_motion() != 0:
        if z_at_or_below(release_max_z):
            quick_stop()
            break
        time.sleep(POLL)
    dr.mwait(0)
    return z_at_or_below(release_max_z)


def place_block(tag, target, transfer_z, place_z):
    approach = at_z(target, transfer_z)
    move_linear(approach)

    # 티치한 놓기 Z 가 최종 Z 보다 높으면 그 높이로 접근
    entry_z = target[2]
    if entry_z <= place_z:
        entry_z = place_z + 5.0
    entry_z = min(entry_z, transfer_z)

    for attempt in range(1, PLACE_ATTEMPTS + 1):
        move_linear(at_z(target, entry_z))
        start_compliance()

        reached = lower_to_release_height(target, place_z)
        result = "놓음" if reached else "미도달"
        log(f"{tag} 시도 {attempt}: 기준 Z≤{place_z + 5.0:6.1f}  {zf()} → {result}")
        if reached:
            release()

        move_linear(approach)
        dr.release_compliance_ctrl()
        if reached:
            return True

    log(f"{tag} {PLACE_ATTEMPTS}회 모두 미도달 → 블록 쥔 채 중단")
    return False


# ---------------------------------------------------------------- 전체 흐름
def run():
    home = dr.posj(*HOME_J)
    transfer_z = max(PICK_ORIGIN[2], RELEASE_ORIGIN[2]) + TRANSFER_CLEAR

    dr.movej(home, vel=VELJ, acc=ACCJ)
    grip()  # 빈 그리퍼를 닫은 채로 측정

    measured = []  # [top_z, source_pose, source_index]
    for row in range(3):
        for column in range(3):
            n = len(measured) + 1
            pose = grid_pose(PICK_ORIGIN, row, column)
            top_z = measure_top(f"[측정 {n}/9]", pose, transfer_z)
            if top_z is None:
                return
            measured.append([top_z, pose, n - 1])

    release()

    # 낮은 블록부터 도착 보드 순서대로 배치 (집는 순서는 측정 순서 유지)
    ranked = sorted(measured, key=lambda m: m[0])
    destinations = [None] * len(measured)
    for rank, (_, _, source_index) in enumerate(ranked):
        destinations[source_index] = grid_pose(RELEASE_ORIGIN, rank // 3, rank % 3)

    for top_z, source, source_index in measured:
        n = source_index + 1
        source_above = at_z(source, transfer_z)
        pick_z = top_z - PICK_DEPTH
        log(f"[집기 {n}/9] 윗면 Z={top_z:7.2f} → 집기 Z={pick_z:7.2f}")

        move_linear(source_above)
        move_linear(at_z(source, pick_z))
        grip()
        move_linear(source_above)
        if not place_block(f"[놓기 {n}/9]", destinations[source_index], transfer_z, pick_z):
            return

    dr.movej(home, vel=VELJ, acc=ACCJ)
    log("완료")


def main(args=None):
    global dr, node, log, stop_client, MoveStop

    # Ctrl+C 때 rclpy 가 먼저 종료되지 않게 해서, 비동기 이동 중이어도 정지 명령을 보낼 수 있게 함
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("block_pick_n_place", namespace=ROBOT_ID)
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

    if None in (HOME_J, PICK_ORIGIN, RELEASE_ORIGIN):
        node.get_logger().error("HOME_J / PICK_ORIGIN / RELEASE_ORIGIN 티치 좌표를 먼저 채우세요")
        node.destroy_node()
        rclpy.shutdown()
        return

    # DSR_ROBOT2 는 서비스 준비 여부를 확인하지 않고 바로 요청하므로, 준비될 때까지 먼저 기다린다.
    for client in (
        dr._ros2_set_current_tool, dr._ros2_set_current_tcp,
        dr._ros2_set_digital_output, dr._ros2_movej, dr._ros2_movel,
        dr._ros2_check_motion, dr._ros2_move_wait, dr._ros2_set_ref_coord,
        dr._ros2_task_compliance_ctrl, dr._ros2_release_compliance_ctrl,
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
        # 이동 중이면 멈추고 순응제어 해제. 블록을 쥐고 있을 수 있으므로 자동 home 복귀는 하지 않음.
        try:
            stop_if_moving()
            dr.release_compliance_ctrl()
        except Exception as e:
            node.get_logger().error(f"Cleanup failed: {e}")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
