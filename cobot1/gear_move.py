import copy
import rclpy
import DR_init
import sys

rclpy.init(args=sys.argv)

# for single robot
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
VELOCITY, ACC = 30, 30
# z 축 강성 100으로 낮춰 -z축으로  힘을 더 많이 받을 수 있도록 강성을 낮춰줌
CUSTOM_STIFFNESS = [3000, 3000, 100, 400, 400, 400]

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL
node = rclpy.create_node('gear_move_node', namespace=ROBOT_ID)
DR_init.__dsr__node=node

from DSR_ROBOT2 import *

# ===============================
# 전역 변수 및 기본 설정
# ===============================

# 1번 위치 위쪽 좌표
pos1_pose_up = posx(574.07, 149.69, 340.0, 0.0, -180.0, 0.0)

# 2번 위치 위쪽 좌표
pos3_pose_up = posx(276.04, 147.85, 340.75, 0.0, -180.0, 0.0)

pos2_pose_up = posx(274.45, -151.64, 340.0, 0.0, -180.0, 0.0)

# 외력 감지 기준값
FORCE_THRESHOLD = -5.0

# 물체를 잡기 위해 접촉 위치에서 위로 올릴 높이
GRIPPER_Z_OFFSET = 45.0

# 아래로 내려갈 거리
DOWN_DISTANCE = 85.0

# 그리퍼 상태
# 0 : 물체를 잡고 있지 않은 상태
# 1 : 물체를 잡고 있는 상태
gripper_status = 0


# ===============================
# 그리퍼 초기화 함수
# ===============================

def gripper_init():
    global gripper_status

    # 1번 위치 위쪽으로 이동
    movel(pos3_pose_up, 50, 50)

    # 그리퍼 열기
    open_gripper()

    # 그리퍼 상태 초기화
    # gripper_status = 0

    return


# ===============================
# 그리퍼 열기 함수
# ===============================

def open_gripper():
    global gripper_status

    # 그리퍼 열기
    set_digital_output(1, OFF)
    set_digital_output(2, ON)
    mwait(1.5)

    # 그리퍼 상태 변경
    gripper_status = 0

    return


# ===============================
# 그리퍼 닫기 함수
# ===============================

def close_gripper(contact_pos):
    global gripper_status

    # 접촉 위치를 복사해서 사용
    grip_pos = copy.deepcopy(contact_pos)

    # 그리퍼가 물체를 잡을 수 있도록 Z축 방향으로 위로 이동
    grip_pos[2] += GRIPPER_Z_OFFSET

    # 보정 위치로 이동
    movel(grip_pos, 50, 50)

    # 그리퍼 닫기
    set_digital_output(2, OFF)
    set_digital_output(1, ON)
    mwait(3)

    # 그리퍼 상태 변경
    gripper_status = 1

    return


# ===============================
# 아래로 내려가다가 외력이 감지되면 멈추는 함수
# ===============================

def move_down_until_contact(up_pose):
    # 현재 상단 위치를 복사
    down_pose = copy.deepcopy(up_pose)

    # 아래 방향으로 충분히 내려갈 목표 위치 설정
    down_pose[2] -= DOWN_DISTANCE

    print("토크 센서 영점 조절")
    mwait(0.2)

    # 아래 방향으로 비동기 이동 시작
    movel(down_pose, 15, 15)

    task_compliance_ctrl(CUSTOM_STIFFNESS)

    set_desired_force([0, 0, -150, 0, 0, 0], [0, 0, 1, 0, 0, 0])
    
    while True:

        rclpy.spin_once(node, timeout_sec=0.1)

        try:
            force_ext = get_tool_force(DR_BASE)
            force_z = force_ext[2]
            
        except IndexError:
            continue 

        if force_z > FORCE_THRESHOLD:
            print("감지 바닥")
            break

        # set_desired_force([0, 0, -50, 0, 0, 0], [0, 0, 1, 0, 0, 0])

    currnet_pos = get_current_posx(DR_BASE)[0]
    print("탈알ㅊ루")
    # currnet_pos[2] += 40    
    release_force(0.5)
    release_compliance_ctrl()
    
    # movel(currnet_pos, 15, 15)

    # close_gripper()

    # movel(up_pose, 20, 20)

    return currnet_pos


# ===============================
# 특정 위치에서 물체를 잡는 함수
# ===============================

def pick_at(up_pose):
    global gripper_status
    # 해당 위치 위쪽으로 이동
    movel(up_pose, 50, 50)

    # 아래로 내려가다가 외력이 감지되면 정지하고 접촉 위치 반환
    contact_pos = move_down_until_contact(up_pose)

    # 현재 물체를 잡고 있지 않은 상태라면 물체 잡기
    if gripper_status == 0:
        close_gripper(contact_pos)

    # 이미 물체를 잡고 있는 상태라면 추가 동작 없이 유지
    else:
        pass

    # 잡은 상태로 다시 위쪽 위치로 이동
    movel(up_pose, 50, 50)

    return


# ===============================
# 특정 위치에서 물체를 내려놓는 함수
# ===============================

def place_at(up_pose):
    
    
    global gripper_status

    # 해당 위치 위쪽으로 이동
    movel(up_pose, 50, 50)

    # 아래로 내려가다가 외력이 감지되면 정지하고 접촉 위치 반환
    contact_pos = move_down_until_contact(up_pose)

    # 현재 물체를 잡고 있는 상태라면 물체 내려놓기
    if gripper_status == 1:
        open_gripper()

    # 현재 물체를 잡고 있지 않은 상태라면 추가 동작 없이 유지
    else:
        pass

    # 내려놓은 후 다시 위쪽 위치로 이동
    movel(up_pose, 50, 50)

    return contact_pos


def start():
        
    
    print("start!")
    gripper_init()
    # 1번 위치에서 내려가서 물체 잡기
    pick_at(pos2_pose_up)

    # 2번 위치로 이동 후 내려가서 물체 내려놓기
    place_at(pos1_pose_up)

    # 2번 위치에서 다시 내려가서 물체 잡기
    pick_at(pos1_pose_up)

    # 1번 위치로 이동 후 내려가서 물체 내려놓기
    place_at(pos2_pose_up)


# ===============================
# 메인 반복 동작
# ===============================

def main():
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)

    try:
        while rclpy.ok():
            start()
    except KeyboardInterrupt:
        print("\n🚨 [긴급 정지] 강제 종료 시그널 감지! 로봇을 즉시 멈춥니다.")
    
    finally:
        print("ROS2 종료")
        rclpy.shutdown()


# ===============================
# 프로그램 실행
# ===============================
if __name__ == "__main__":

    main()
    rclpy.shutdown()
