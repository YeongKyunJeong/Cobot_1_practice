import time

import rclpy
import DR_init

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
VELOCITY, ACC = 30, 30
CYCLE = 3
MONITOR_INTERVAL = 2.0  # 이동 중 토크/외력 읽는 간격 (초)

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("simple_move", namespace=ROBOT_ID)

    DR_init.__dsr__node = node

    try:
        from DSR_ROBOT2 import (
            set_tool,
            set_tcp,
            movej,
            movel,
            amovej,
            amovel,
            check_motion,
            get_current_posj,
            get_current_posx,
            get_joint_torque,
            get_external_torque,
            get_tool_force,
            DR_BASE,
        )

        from DR_common2 import posx, posj

    except ImportError as e:
        node.get_logger().info(f"Error importing DSR_ROBOT2 : {e}")
        return

    # DSR_ROBOT2 는 서비스가 준비됐는지 확인하지 않고 바로 요청을 보낸다.
    # 서비스가 아직 안 보일 때 보낸 요청은 유실되어 영원히 멈추므로, 먼저 준비될 때까지 기다린다.
    import DSR_ROBOT2
    for client in (
        DSR_ROBOT2._ros2_set_current_tool,
        DSR_ROBOT2._ros2_set_current_tcp,
        DSR_ROBOT2._ros2_movej,
        DSR_ROBOT2._ros2_movel,
        DSR_ROBOT2._ros2_get_current_posj,
        DSR_ROBOT2._ros2_get_current_posx,
        DSR_ROBOT2._ros2_get_joint_torque,
        DSR_ROBOT2._ros2_get_external_torque,
        DSR_ROBOT2._ros2_get_tool_force,
        DSR_ROBOT2._ros2_check_motion,
    ):
        while not client.wait_for_service(timeout_sec=1.0):
            node.get_logger().info(f"Waiting for service {client.srv_name} ...")
    node.get_logger().info("DSR services ready")

    set_tool("Tool Weight")
    set_tcp("GripperDA_v1")

    # (이전 코드) 아래 새 코드의 homej 와 시작 movej 로 대체
    # homej = posj([0.0, 0.0, 90.0, 0.0, 90.0, 0.0])
    # posj1 = posj([0.0, 0.0, 90.0, 0.0, 30.0, 0.0])
    #
    # posx1 = posx([350.0, 34.5, 350.0, 45.0, 180.0, 45.0])
    # posx2 = posx([350.0, 34.5, 300.0, 45.0, 180.0, 45.0])
    #
    # movej(homej, vel=VELOCITY, acc=ACC)

    homej = posj(0, 0, 90, 0, 90, 0)

    # 비동기 이동(amovej / amovel)을 보낸 뒤, 움직임이 끝날 때까지
    # MONITOR_INTERVAL 마다 토크 / 외력 값을 읽어서 출력한다.
    def log_force(tag):
        # 조인트센서 토크 값을 리턴합니다.
        torque_joint = get_joint_torque()
        # 각 관절에서 외력에 의해 발생하는 토크 값을 리턴합니다.
        torque_ext = get_external_torque()
        # 기준좌표계(DR_BASE)에서의 툴에 작용하는 외력 값을 리턴합니다.
        force_ext = get_tool_force(DR_BASE)
        node.get_logger().info(f"[{tag}] joint torque:{torque_joint}")
        node.get_logger().info(f"[{tag}] external torque:{torque_ext}")
        node.get_logger().info(f"[{tag}] tool force (base):{force_ext}")

    def wait_motion_with_monitor(tag):
        time.sleep(0.2)  # 명령 직후 바로 확인하면 아직 동작 전(0)으로 읽힐 수 있어 잠깐 대기
        while check_motion() != 0:  # 0 = 정지, 1 = 준비, 2 = 동작 중
            log_force(tag)
            # 다음 읽기까지 기다리되, 그 사이 동작이 끝나면 바로 빠져나온다
            t_end = time.time() + MONITOR_INTERVAL
            while time.time() < t_end and check_motion() != 0:
                time.sleep(0.1)

    try:
        # 1) 조인트 home 으로 이동 후 현재 조인트 위치 출력
        amovej(homej, vel=50, acc=50)
        wait_motion_with_monitor("movej home")

        cur_posj = get_current_posj()
        node.get_logger().info("posj:{}".format(str(cur_posj)))

        # 2) 작업공간 home 으로 직선 이동 후 현재 작업공간 위치 출력
        home_px = posx(400, 200, 300, 0, 180, 0)
        amovel(home_px, vel=50, acc=50)
        wait_motion_with_monitor("movel home_px")

        cur_posx, sol = get_current_posx()
        node.get_logger().info("posx:{}".format(str(cur_posx)))

        # 3) 정지 후 토크 / 외력 값 한 번 더 읽기
        log_force("stopped")

        # (이전 코드) posj1 / posx1 / posx2 반복 동작 - 새 코드로 대체
        # for i in range(CYCLE):
        #     node.get_logger().info(f"Cycle {i+1}")
        #
        #     node.get_logger().info(f"Moving to joint position: {posj1}")
        #     movej(posj1, vel=VELOCITY, acc=ACC)
        #
        #     node.get_logger().info(f"Moving to task position: {posx1}")
        #     movel(posx1, vel=VELOCITY, acc=ACC)
        #
        #     node.get_logger().info(f"Moving to task position: {posx2}")
        #     movel(posx2, vel=VELOCITY, acc=ACC)

    except KeyboardInterrupt:
        node.get_logger().info("Program Stopped")

    except Exception as e:
        node.get_logger().info(f"Robot Error: {e}")

    finally:
        movej(homej, vel=VELOCITY, acc=ACC)
        node.destroy_node()
        rclpy.shutdown()      


if __name__ == "__main__":
    main()