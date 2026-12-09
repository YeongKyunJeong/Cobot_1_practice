# Global_pick_position : 시작 보드 중앙 가장 높은 블록의 꼭대기 정중앙에 그리퍼를 댔을 때 posx
# Global_release_position : 도착 보드 중앙 가장 높은 블록의 꼭대기 정중앙에 그리퍼를 댔을 때 posx
# Global_home_position 
TOOL_ABC = [-180, -180, 0] # To.D 확인 후 진짜 값 추가하기
BLOCK_INTERVAL = 510 # 510 mm

BLOCK_HEIGHT_ERR = 3
STD_VEL = 250
STD_ACC = 1000
BLOCK_GRIP_HEIGHT = None # To.D 확인 후 진짜 값 추가하기
BLOCK_RELEASE_HEIGHT = BLOCK_GRIP_HEIGHT + 30 # 블록을 놓을 때 그리퍼를 여는 TCP Z
BLOCK_HEIGHTS = [0 ,0, 0] # To.D 블록 3개 높이 확인 후 값 추가
BLOCK_GRIP_READY_HEIGHT = Global_pick_position + 10

filled = [0, 0, 0]

def fail_task(message):
    tp_log("STOP: " + message)
    exit()

def target_at(xyz):
    return posx(xyz[0], xyz[1], xyz[2], TOOL_ABC[0], TOOL_ABC[1], TOOL_ABC[2])

def move_at(posx, vel = STD_VEL, acc = STD_VEL):
    target_pos = posx
    if movel(target_pos, vel=vel, acc=acc, radius=0, ref=DR_BASE) != 0:
        fail_task("Linear move failed")


# 높이 찾기 시작 위치
def get_posx_on_board(xyz, xi, yi):
    dx = xi - 1
    dy = yi - 1
    pos =  [xyz[0] + dx*BLOCK_INTERVAL, xyz[1] + dy*BLOCK_INTERVAL, BLOCK_GRIP_READY_HEIGHT]
    return target_at(pos)     
    

# 순응 모드 + 힘 모드
def change_compliance_and_force(press_n, contact_n, stop_z) -> float:
    # press_n: 아래로 누를 목표 힘의 크기(N)
    # contact_n: 접촉으로 판정할 힘의 크기(N)
    # stop_z: 빈 홈에서 탐색을 중단할 BASE TCP Z(mm)
    if not (0 < contact_n < press_n):
        fail_task("Check contact and pressing force")

    if set_ref_coord(DR_BASE) != 0:
        fail_task("Could not select BASE")

    pose, sol = get_current_posx(DR_BASE)
    if pose[2] <= stop_z:
        fail_task("Already at or below probe limit")

    if check_force_condition(DR_AXIS_Z, min=contact_n, ref=DR_BASE):
        fail_task("Already in contact before probing")

    if task_compliance_ctrl() != 0:
        fail_task("Could not start compliance")

    contact_z = None
    try:
        try:
            result = set_desired_force(
                [0, 0, -press_n, 0, 0, 0],
                dir=[0, 0, 1, 0, 0, 0],
                time=0.2,    # 0.2초에 걸쳐 힘을 올림
                mod=DR_FC_MOD_REL
            )
            if result == 0:  # 명령 성공
                for i in range(500):    # 센서를 500번 확인
                    touching = check_force_condition(
                        DR_AXIS_Z, min=contact_n, ref=DR_BASE
                    )
                    pose, sol = get_current_posx(DR_BASE)

                    if pose[2] <= stop_z:
                        break
                    if touching:
                        contact_z = pose[2]
                        break
                    wait(0.02)
        finally:
            force_off = release_force()
    finally:
        compliance_off = release_compliance_ctrl()

    if force_off != 0 or compliance_off != 0:
        fail_task("Could not release force or compliance")
    if result != 0:
        fail_task("Could not apply pressing force")
    if contact_z == None:
        fail_task("No valid contact within probe limits")

    return contact_z

# 힘 측정 후 높이 측정
def check_force_and_height_idx(posx) -> int:
    height = change_compliance_and_force(30, 20, BLOCK_GRIP_HEIGHT)
    for i in range(3):
        if abs(height - BLOCK_HEIGHTS[i]) < BLOCK_HEIGHT_ERR:
            return i
    return -1 # error

def grip():
    set_digital_output(1, 1)
    set_digital_output(2, 0)
    wait(1.0)

def release():
    set_digital_output(1, 0)
    set_digital_output(2, 1)
    wait(1.0)

# 짚기
def pick_block(ready_posx):
    dz = BLOCK_GRIP_HEIGHT - ready_posx[2]
    grip_posx = trans(ready_posx, [0, 0, dz, 0, 0, 0], DR_BASE, DR_BASE)
    move_at(ready_posx)
    release()
    move_at(grip_posx)
    grip()
    move_at(ready_posx)

# 놓기
def place_block(ready_posx):
    dz = BLOCK_RELEASE_HEIGHT - ready_posx[2]
    release_posx = trans(ready_posx, [0, 0, dz, 0, 0, 0], DR_BASE, DR_BASE)
    move_at(ready_posx)
    move_at(release_posx)
    release()
    move_at(ready_posx)

def solution():
    move_at(Global_home_position)
    for yi in range(3):
        for xi in range(3):
            grip()
            start_check_posx = get_posx_on_board(Global_pick_position, xi, yi)
            # 측정 시작 위치로 이동
            move_at(start_check_posx)
            # 높이 측정
            block_height_idx = check_force_and_height_idx(start_check_posx)
            # 블록 집기
            pick_block(start_check_posx)
            target_posx = get_posx_on_board(Global_release_position, block_height_idx, filled[block_height_idx])
            # 블록 놓기
            place_block(target_posx)
            filled[block_height_idx] += 1

solution()