import time
import cv2
import threading
import numpy as np
import rospy
import math
from functools import wraps
import sys

from image_Tag_converter import ImgConverter
from image_Tag_converter import TagConverter

sys.path.append("/home/lemon/catkin_ws/src/aelos_smart_ros")
from leju import base_action


# 定义一些参数
Chest_img = None
ChestOrg = None

marker = None

chest_circle_x = None
chest_circle_y = None
Debug = 0

# 不同色块的hsv范围
color_range = {
    'green': [(35, 40, 40), (77, 255, 255)],
    'orange': [(0, 80, 80), (15, 255, 255)]
}


# ******************************************动作函数***********************************************
# 放下箱子
def Box_Down(n):
    for i in range(0, n):
        base_action.action("PutCubeDown")
        time.sleep(0.5)


# 后退
def Box_Back(n):
    for i in range(0, n):
        base_action.action("BoxBack1Run")
        time.sleep(0.5)


def Box_Back1(n):
    for i in range(0, n):
        base_action.action("BoxBack2-1")
        time.sleep(0.5)


def Back2(n):
    for i in range(0, n):
        base_action.action("Back2Run")
        time.sleep(0.5)


def Back1(n):
    for i in range(0, n):
        base_action.action("Back1Run")
        time.sleep(0.5)


# 前进
def go_fast(n):
    for i in range(0, n):
        base_action.action("Forwalk01")
        time.sleep(0.5)


def go_fast1(n):
    for i in range(0, n):
        base_action.action("FastForward1s")
        time.sleep(0.5)


def go_fast2(n):
    for i in range(0, n):
        base_action.action("FastForward2s")
        time.sleep(0.5)


def go_fast3(n):
    for i in range(0, n):
        base_action.action("FastForward3s")
        time.sleep(0.5)


def box_go(n):
    for i in range(0, n):
        base_action.action("BoxForward02")
        time.sleep(0.5)


def box_go1(n):
    for i in range(0, n):
        base_action.action("BoxForward1s")
        time.sleep(1)


def box_go2(n):
    for i in range(0, n):
        base_action.action("BoxForward2s")
        time.sleep(1)


def box_go3(n):
    for i in range(0, n):
        base_action.action("BoxForward3s")
        time.sleep(1)


# 侧移
def L_move1(n):
    for i in range(0, n):
        base_action.action("Left02move")
        print('左移1.5cm')
        time.sleep(0.5)


def L_move2(n):
    for i in range(0, n):
        base_action.action('move_left')
        time.sleep(0.5)


def BoxL_move1(n):
    for i in range(0, n):
        base_action.action("BoxLeft1")
        time.sleep(1)


def BoxL_move2(n):
    for i in range(0, n):
        base_action.action('Box_move_left')
        time.sleep(1)


def R_move1(n):
    for i in range(0, n):
        base_action.action("Right02move")
        time.sleep(0.5)


def R_move2(n):
    for i in range(0, n):
        base_action.action('move_right')
        time.sleep(0.5)


def BoxR_move1(n):
    for i in range(0, n):
        base_action.action("BoxRight1")
        time.sleep(1)


def BoxR_move2(n):
    for i in range(0, n):
        base_action.action('Box_move_right')
        time.sleep(1)


# 转向
def L_turn1(n):
    for i in range(0, n):
        base_action.action("turn003L")
        time.sleep(0.5)


def L_turn2(n):
    for i in range(0, n):
        base_action.action("LeftTurn1s")
        time.sleep(0.5)


def BoxL_turn1(n):
    for i in range(0, n):
        base_action.action("BoxTurnL1")
        time.sleep(1)


def BoxL_turn2(n):
    for i in range(0, n):
        base_action.action("BoxLeftTurn1s")
        time.sleep(1)


def R_turn1(n):
    for i in range(0, n):
        base_action.action("turn003R")
        time.sleep(0.5)


def R_turn2(n):
    for i in range(0, n):
        base_action.action("RightTurn1s")
        time.sleep(0.5)


def BoxR_turn1(n):
    for i in range(0, n):
        base_action.action("BoxTurnR1")
        time.sleep(1)


def BoxR_turn2(n):
    for i in range(0, n):
        base_action.action("BoxRightTurn1s")
        time.sleep(1)


# 获取图像
def get_img():
    global Chest_img, ChestOrg
    global ret
    image_reader_chest = ImgConverter()
    while True:
        ret, ChestOrg = image_reader_chest.chest_image()
        time.sleep(0.3)
        if ChestOrg is not None:
            Chest_img = ChestOrg
            time.sleep(0.05)
        else:
            time.sleep(0.3)
            print("暂时未获取到图像")


th2 = threading.Thread(target=get_img)
th2.setDaemon(True)
th2.start()


# 查找海绵
def find_box(img, color_name):
    global chest_circle_x, chest_circle_y
    if img is None:
        print('等待获取图像中...')
        time.sleep(0.3)
    else:
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        if color_name == 'green':
            lower = np.array([40, 100, 50])
            upper = np.array([60, 255, 200])
        else:
            print(f'未定义的颜色: {color_name}')
            return

        mask = cv2.inRange(hsv, lower, upper)
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if len(contours) != 0:
            area = []
            valid_contours = []
            for cn in contours:
                contour_area = math.fabs(cv2.contourArea(cn))
                if contour_area > 1000:
                    approx = cv2.approxPolyDP(cn, 0.04 * cv2.arcLength(cn, True), True)
                    area.append(contour_area)
                    valid_contours.append(cn)

            if len(valid_contours) != 0:
                max_index = np.argmax(area)
                x, y, w, h = cv2.boundingRect(valid_contours[max_index])
                chest_circle_x = x + w // 2
                chest_circle_y = y + h // 2

                cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.circle(img, (int(chest_circle_x), int(chest_circle_y)), 5, (0, 0, 255), -1)

                print('A', 'x=', chest_circle_x, 'y=', chest_circle_y)

                if Debug:
                    cv2.imshow("Box", img)
                    cv2.waitKey(2000)
            else:
                print('未找到符合条件的四边形海绵')
        else:
            print('正在寻找目标')


# 搬箱子
def goto_box():
    global level, ID
    if chest_circle_x is None:
        L_turn1(1)
        print('等待中获取坐标中...')
        time.sleep(0.3)
    else:
        if chest_circle_x < 275:
            print("正在左侧移 ", chest_circle_x)
            base_action.action("Left3move")
            time.sleep(0.5)
        elif chest_circle_x < 295:
            print("正在左侧移 ", chest_circle_x)
            base_action.action("Left02move")
            time.sleep(0.5)
        elif chest_circle_x > 365:
            print("正在右侧移 ", chest_circle_x)
            base_action.action("Right3move")
            time.sleep(0.5)
        elif chest_circle_x > 345:
            print("正在右侧移 ", chest_circle_x)
            base_action.action("Right02move")
            time.sleep(0.5)
        else:
            if chest_circle_y < 380:
                print("前进", chest_circle_y)
                base_action.action("FastForward1s")
                time.sleep(0.5)
            else:
                print("开始抱箱子")
                base_action.action("Forwalk01")
                base_action.action("GrabCube")
                base_action.action("LiftCubeUp")
                level = "end_box"


# ***************************************闭环转向函数（新增）****************************************
def rotate_to_angle(target_theta_offset, current_step, tag_converter, max_attempts=15):
    """
    原地旋转直到 theta_error 进入精调阈值 (<=10°)
    target_theta_offset: 目标角度偏移量 (theta_offset)
    current_step: 1 或 2，决定使用抱箱动作还是空载动作
    tag_converter: TagConverter 实例，用于读取最新 tag
    max_attempts: 最大旋转次数，防止无限循环
    """
    print(f"启动闭环转向，目标角度偏移={target_theta_offset}°，最大尝试次数={max_attempts}")
    for attempt in range(max_attempts):
        # 读取最新的 tag 数据
        marker_data = tag_converter.get_nearest_marker()
        if len(marker_data) == 0:
            print("闭环转向：未检测到标签，等待0.5秒...")
            time.sleep(0.5)
            continue

        # 计算当前角度误差
        _, dis_x, dis_y, raw_theta = marker_data
        theta = raw_theta + 90
        theta_error = theta - target_theta_offset
        theta_error = ((theta_error + 180) % 360) - 180   # 归一化到 [-180,180]

        print(f"闭环转向 [{attempt+1}/{max_attempts}] theta_error={theta_error:.2f}°")

        # 如果误差已经在精调范围内，退出
        if abs(theta_error) <= 10:
            print("闭环转向完成，角度误差已 ≤10°")
            return True

        # 根据 step 选择动作
        if current_step == 1:
            left_action = lambda: BoxL_turn2(1)
            right_action = lambda: BoxR_turn2(1)
        else:
            left_action = lambda: L_turn2(1)
            right_action = lambda: R_turn2(1)

        # 执行旋转
        if theta_error > 0:
            print("左转一次")
            left_action()
        else:
            print("右转一次")
            right_action()

        # 等待动作完成并给视觉更新留时间
        time.sleep(0.8)

    print("闭环转向：达到最大尝试次数，强制退出")
    return False


# ***************************************tag对正（修改后）****************************************
def turn_to_tag(dis_x, dis_y, theta, x_offset=0, y_offset=0, theta_offset=0,
                x_threshold=0.06, y_threshold=0.05, theta_threshold=10):
    is_turn_done = False

    x_error = dis_x - x_offset
    y_error = dis_y - y_offset
    theta_error = theta - theta_offset
    # 角度归一化
    theta_error = ((theta_error + 180) % 360) - 180

    # 降低大角度阈值，让22°也能优先转向
    LARGE_ANGLE_THRESHOLD = 15

    print("ID:", marker[0], "dis_x:", dis_x, "dis_y:", dis_y, "theta:", theta, "theta_offset", theta_offset)
    print("x_error:", x_error, "y_error:", y_error, "theta_error:", theta_error)

    if step == 1:
        # 先处理后退（防止太靠前）
        if (x_error < x_threshold - 0.05):
            print("后退", x_error, " < ", x_threshold - 0.05)
            Box_Back(1)

        # 优先处理大角度偏差 -> 使用闭环转向
        elif (theta_error > LARGE_ANGLE_THRESHOLD):
            print("1左转身(大角度闭环)", theta_error, " > ", LARGE_ANGLE_THRESHOLD)
            rotate_to_angle(theta_offset, step, Tag)
            # 转向后直接返回 false，让下一次循环重新评估所有偏差
            return False
        elif (theta_error < -LARGE_ANGLE_THRESHOLD):
            print("1右转身(大角度闭环)", theta_error, " < ", -LARGE_ANGLE_THRESHOLD)
            rotate_to_angle(theta_offset, step, Tag)
            return False

        # 其次处理前后距离
        elif (x_error > x_threshold + 0.12):
            print("向前靠近标签（粗）", x_error, " > ", x_threshold + 0.12)
            box_go2(1)
        elif (x_error > x_threshold + 0.06):
            print("向前靠近标签（精）", x_error, " > ", x_threshold + 0.06)
            box_go(1)

        # 左右平移粗调
        elif (y_error > y_threshold + 0.05):
            print("1左移动(粗)", y_error, " > ", y_threshold + 0.05)
            BoxL_move2(1)
        elif (y_error < -y_threshold - 0.05):
            print("1右移动(粗)", y_error, " < ", -y_threshold - 0.05)
            BoxR_move2(1)

        # 方向精调
        elif (theta_error > theta_threshold + 5):
            print("2左转 ", theta_error, " > ", theta_threshold + 5)
            BoxL_turn1(1)
        elif (theta_error < -theta_threshold - 5):
            print("2右转 ", theta_error, " < ", -theta_threshold - 5)
            BoxR_turn1(1)

        # 左右平移精调
        elif (y_error > y_threshold):
            print("2左移动(精)", y_error, " > ", y_threshold)
            BoxL_move1(1)
        elif (y_error < -y_threshold):
            print("2右移动(精)", y_error, " < ", -y_threshold)
            BoxR_move1(1)

        else:
            is_turn_done = True

    elif step == 2:
        # step 2 同样调整优先级和阈值
        if (x_error < x_threshold - 0.05):
            print("后退", x_error, " < ", x_threshold - 0.05)
            Back2(1)

        elif (theta_error > LARGE_ANGLE_THRESHOLD):
            print("1左转身(大角度闭环)", theta_error, " > ", LARGE_ANGLE_THRESHOLD)
            rotate_to_angle(theta_offset, step, Tag)
            return False
        elif (theta_error < -LARGE_ANGLE_THRESHOLD):
            print("1右转身(大角度闭环)", theta_error, " < ", -LARGE_ANGLE_THRESHOLD)
            rotate_to_angle(theta_offset, step, Tag)
            return False

        elif (x_error > x_threshold + 0.12):
            print("向前靠近标签（粗）", x_error, " > ", x_threshold + 0.12)
            go_fast2(1)
        elif (x_error > x_threshold + 0.06):
            print("向前靠近标签（精）", x_error, " > ", x_threshold + 0.06)
            go_fast(1)

        elif (y_error > y_threshold + 0.05):
            print("1左移动(粗)", y_error, " > ", y_threshold + 0.05)
            L_move2(1)
        elif (y_error < -y_threshold - 0.05):
            print("1右移动(粗)", y_error, " < ", -y_threshold - 0.05)
            R_move2(1)

        elif (theta_error > theta_threshold + 5):
            print("2左转 ", theta_error, " > ", theta_threshold + 5)
            L_turn1(1)
        elif (theta_error < -theta_threshold - 5):
            print("2右转 ", theta_error, " < ", -theta_threshold - 5)
            R_turn1(1)

        elif (y_error > y_threshold):
            print("2左移动(精)", y_error, " > ", y_threshold)
            L_move1(1)
        elif (y_error < -y_threshold):
            print("2右移动(精)", y_error, " < ", -y_threshold)
            R_move1(1)

        else:
            is_turn_done = True

    return is_turn_done


if __name__ == '__main__':
    rospy.init_node('image_listener')
    Tag = TagConverter()
    time.sleep(0.5)
    ID = 0
    step = 1
    level = "start_box"
    time.sleep(5)

    while ChestOrg is None:
        print('wait')
        time.sleep(0.1)

    print('启动')

    while not rospy.is_shutdown():
        if ID == 0:  # 搬箱子
            if level == "start_box":
                find_box(Chest_img, 'green')
                goto_box()
                time.sleep(0.1)
            elif level == "end_box":
                if step == 1:
                    box_go2(2)
                    BoxR_turn2(1)
                elif step == 2:
                    BoxR_turn2(3)
                    step = 1
                ID += 1
        else:
            marker = Tag.get_nearest_marker()

            if len(marker) == 0:
                print("无tag")
                if (ID == 1 and level == "end_box"):
                    print("右转")
                    BoxR_turn2(1)
                elif (ID == 5 and step == 2 and level == "start_moving"):
                    print("右转")
                    R_turn2(1)
            else:
                robot_tag_x = marker[1]
                robot_tag_y = marker[2]
                tag_yaw = marker[3] + 90

                if step == 1:
                    if marker[0] == 1:
                        if ID == 1:
                            level = "start_moving"
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.08, 0.0, 2)
                            if result:
                                print('一号码对正完毕，前进对正二号码')
                                ID += 1
                                box_go1(1)
                                box_go2(2)
                        else:
                            print("前进")
                            box_go2(2)
                            BoxR_move2(3)

                    elif marker[0] == 2:
                        if ID == 2:
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.08, 0.05, 2)
                            if result:
                                print('二号码对正完毕，右侧移对正三号码')
                                ID += 1
                                BoxR_move2(3)
                        else:
                            print("右移")
                            BoxR_move2(1)

                    elif marker[0] == 3:
                        if ID == 3:
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.08, 0.05, 2)
                            if result:
                                print('三号码对正完毕，右侧移对正四号码')
                                ID += 1
                                BoxR_move2(1)
                                BoxR_move1(1)
                                box_go2(2)
                                box_go1(1)
                                box_go1(1)
                        else:
                            print("右移")
                            BoxR_move2(1)

                    elif marker[0] == 4:
                        if ID == 4:
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.12, 0.0, 0)
                            if result:
                                print('四号码对正完毕，左移对正五号码')
                                ID += 1
                                box_go1(2)
                                BoxL_move2(3)
                        else:
                            print("左移")
                            BoxL_move2(1)

                    elif marker[0] == 5:
                        if ID == 5:
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.12, 0.0, 0)
                            if result:
                                print('五号码对正完毕，前进至大本营并放下海绵块')
                                box_go2(3)
                                Box_Down(1)
                                R_turn2(3)
                                step = 2

                elif step == 2:
                    if marker[0] == 5:
                        result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.12, 0.0, 180)
                        level = "reverse_moving"
                        if result:
                            print('五号码对正完毕，左侧移对正六号码')
                            ID += 1
                            go_fast2(1)
                            go_fast1(2)
                    elif marker[0] == 6:
                        if ID == 6:
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.12, -0.1, 0)
                            if result:
                                print('六号码对正完毕，左侧移对正七号码')
                                ID += 1
                                L_move2(4)
                                go_fast2(2)
                                go_fast1(1)
                    elif marker[0] == 7:
                        if ID == 7:
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.06, 0.10, 0)
                            if result:
                                print('七号码对正完毕，右侧移反向对正一号码')
                                R_move2(5)
                    elif marker[0] == 1:
                        result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.1, 0.0, 180)
                        if result:
                            print('一号码对正完毕，前进抓取海绵块')
                            go_fast2(2)
                            ID = 0
                            level = "start_box"
            time.sleep(0.1)