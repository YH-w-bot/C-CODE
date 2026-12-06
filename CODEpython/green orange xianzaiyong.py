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
    'green': [(40, 100, 50), (60, 255, 200)],
    'orange': [(4, 15, 95), (255, 130, 255)]
}


# ******************************************动作函数***********************************************
def Box_Down(n):
    for i in range(0, n):
        base_action.action("PutCubeDown")
        time.sleep(0.5)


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


# 查找海绵（优先选择图像中心最近的目标，无绿色时自动切换橙色）
def find_box(img, color_name):
    global chest_circle_x, chest_circle_y
    if img is None:
        print('等待获取图像中...')
        time.sleep(0.3)
        return

    # 准备要尝试的颜色列表，优先用传入的颜色，找不到再换备用色
    colors_to_try = [color_name]
    if color_name == 'green':
        colors_to_try.append('orange')  # 绿色找不到时自动切换橙色

    found = False
    for target_color in colors_to_try:
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        if target_color in color_range:
            lower = np.array(color_range[target_color][0])
            upper = np.array(color_range[target_color][1])
        else:
            continue

        mask = cv2.inRange(hsv, lower, upper)
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        valid_contours = []
        for cn in contours:
            contour_area = math.fabs(cv2.contourArea(cn))
            if contour_area > 1000:
                valid_contours.append(cn)

        if len(valid_contours) > 0:
            img_h, img_w = img.shape[:2]
            img_center_x = img_w / 2
            img_center_y = img_h / 2

            best_distance = float('inf')
            best_cx = best_cy = 0
            best_bbox = None

            for cn in valid_contours:
                x, y, w, h = cv2.boundingRect(cn)
                cx = x + w // 2
                cy = y + h // 2
                dist = math.sqrt((cx - img_center_x)**2 + (cy - img_center_y)**2)
                if dist < best_distance:
                    best_distance = dist
                    best_cx = cx
                    best_cy = cy
                    best_bbox = (x, y, w, h)

            chest_circle_x = best_cx
            chest_circle_y = best_cy
            x, y, w, h = best_bbox

            cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.circle(img, (int(chest_circle_x), int(chest_circle_y)), 5, (0, 0, 255), -1)

            print('找到', target_color, '海绵: x=', chest_circle_x, 'y=', chest_circle_y)
            if Debug:
                cv2.imshow("Box", img)
                cv2.waitKey(2000)
            found = True
            break  # 找到一种颜色后退出循环

    if not found:
        print('未找到符合条件的海绵')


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


# ***************************************tag对正（放宽角度，减少后退）****************************************
def turn_to_tag(dis_x, dis_y, theta, x_offset=0, y_offset=0, theta_offset=0,
                x_threshold=0.06, y_threshold=0.05, theta_threshold=25):
    global last_theta_error
    is_turn_done = False

    x_error = dis_x - x_offset
    y_error = dis_y - y_offset
    theta_error = theta - theta_offset
    theta_error = ((theta_error + 180) % 360) - 180
    last_theta_error = theta_error

    print("ID:", marker[0], "dis_x:", dis_x, "dis_y:", dis_y, "theta:", theta, "theta_offset", theta_offset)
    print("x_error:", x_error, "y_error:", y_error, "theta_error:", theta_error)

    if step == 1:
        LARGE_ANGLE_THRESHOLD = 30

        if x_error < -0.05:
            print("后退（太近）", x_error, " < -0.05")
            Box_Back(1)

        elif theta_error > LARGE_ANGLE_THRESHOLD:
            print("1左转身(大)", theta_error, " > ", LARGE_ANGLE_THRESHOLD)
            BoxL_turn2(1)
        elif theta_error < -LARGE_ANGLE_THRESHOLD:
            print("1右转身(大)", theta_error, " < ", -LARGE_ANGLE_THRESHOLD)
            BoxR_turn2(1)

        elif x_error > x_threshold + 0.12:
            print("向前靠近标签（粗）", x_error, " > ", x_threshold + 0.12)
            box_go2(1)
        elif x_error > x_threshold + 0.06:
            print("向前靠近标签（精）", x_error, " > ", x_threshold + 0.06)
            box_go(1)

        elif y_error > y_threshold + 0.05:
            print("1左移动(粗)", y_error, " > ", y_threshold + 0.05)
            BoxL_move2(1)
        elif y_error < -y_threshold - 0.05:
            print("1右移动(粗)", y_error, " < ", -y_threshold - 0.05)
            BoxR_move2(1)

        elif theta_error > theta_threshold:
            print("2左转(中)", theta_error, " > ", theta_threshold)
            BoxL_turn1(1)
        elif theta_error < -theta_threshold:
            print("2右转(中)", theta_error, " < ", -theta_threshold)
            BoxR_turn1(1)

        elif y_error > y_threshold:
            print("2左移动(精)", y_error, " > ", y_threshold)
            BoxL_move1(1)
        elif y_error < -y_threshold:
            print("2右移动(精)", y_error, " < ", -y_threshold)
            BoxR_move1(1)

        else:
            is_turn_done = True

    elif step == 2:
        x_threshold_back = 0.12
        y_threshold_back = 0.08
        theta_coarse = 35

        if x_error < -0.03:
            print("后退（太近）", x_error, " < -0.03")
            Back2(1)

        elif theta_error > theta_coarse:
            print("右转身(大)", theta_error, " > ", theta_coarse)
            R_turn2(1)
        elif theta_error < -theta_coarse:
            print("左转身(大)", theta_error, " < ", -theta_coarse)
            L_turn2(1)

        elif x_error > x_threshold_back:
            print("向前靠近", x_error, " > ", x_threshold_back)
            go_fast2(1)

        elif y_error > y_threshold_back:
            print("左移动", y_error, " > ", y_threshold_back)
            L_move2(1)
        elif y_error < -y_threshold_back:
            print("右移动", y_error, " < ", -y_threshold_back)
            R_move2(1)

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

    lost_count = 0
    MAX_LOST = 12
    RETREAT_THRESHOLD = 6
    MAX_SEARCH_TURNS = 30
    last_theta_error = 0
    search_alternate = False

    while not rospy.is_shutdown():
        if ID == 0:
            if level == "start_box":
                find_box(Chest_img, 'green')  # 内部会自动切换橙色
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
            if step == 2 and ID == 5:
                print("进入回程5号搜索模式，原地旋转寻找5号tag...")
                search_count = 0
                found_and_done = False
                while not rospy.is_shutdown() and search_count < MAX_SEARCH_TURNS:
                    current_marker = Tag.get_nearest_marker()
                    if len(current_marker) > 0 and current_marker[0] == 5:
                        marker = current_marker
                        robot_tag_x = marker[1]
                        robot_tag_y = marker[2]
                        tag_yaw = marker[3] + 90
                        result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.12, 0.0, 180,
                                             theta_threshold=25)
                        if result:
                            print('五号码反向对正完毕，开始向六号码移动')
                            ID += 1
                            go_fast2(1)
                            go_fast1(2)
                            found_and_done = True
                            break
                    else:
                        print("搜索5号: 小步左转")
                        L_turn1(1)
                        search_count += 1
                        time.sleep(0.2)
                if not found_and_done:
                    print("搜索5号超时，停止运行")
                    break
                lost_count = 0
                continue

            marker = Tag.get_nearest_marker()

            if len(marker) == 0:
                lost_count += 1
                print("无tag, lost_count:", lost_count)

                if lost_count == 1:
                    if last_theta_error > 0:
                        print("根据上次误差，优先右转寻找")
                        search_alternate = False
                    else:
                        print("根据上次误差，优先左转寻找")
                        search_alternate = True

                if lost_count > MAX_LOST:
                    print("丢失次数过多，尝试组合动作找回...")
                    if step == 1:
                        Box_Back(1)
                        BoxR_turn2(1)
                    else:
                        Back2(1)
                        R_turn2(1)
                    lost_count = 0
                elif lost_count > RETREAT_THRESHOLD:
                    print("丢失较多，尝试后退找回...")
                    if step == 1:
                        Box_Back(1)
                    else:
                        Back2(1)
                    lost_count = RETREAT_THRESHOLD
                else:
                    if search_alternate:
                        print("无tag搜索：小步左转")
                        if step == 1:
                            BoxL_turn1(1)
                        else:
                            L_turn1(1)
                    else:
                        print("无tag搜索：小步右转")
                        if step == 1:
                            BoxR_turn1(1)
                        else:
                            R_turn1(1)
                    search_alternate = not search_alternate
                    time.sleep(0.2)
            else:
                lost_count = 0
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
                                box_go1(1)
                                box_go2(2)
                        else:
                            print("前进")
                            box_go2(1)
                            BoxR_move2(3)

                    elif marker[0] == 2:
                        if ID == 2:
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.08, 0.05, 2)
                            if result:
                                print('二号码对正完毕，右侧移对正三号码')
                                ID += 1
                                box_go1(1)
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
                                BoxL_turn1(1)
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
                                box_go1(1)
                                BoxL_move2(2)
                                time.sleep(0.5)
                                Box_Back(1)
                        else:
                            print("左移")
                            BoxL_move2(1)

                    elif marker[0] == 5:
                        if ID == 5:
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.12, 0.0, 0)
                            if result:
                                print('五号码对正完毕，前进至大本营并放下海绵块')
                                box_go1(1)
                                time.sleep(0.5)
                                box_go1(2)
                                Box_Down(1)
                                R_turn2(3)
                                step = 2

                elif step == 2:
                    if marker[0] == 6:
                        if ID == 6:
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.12, -0.1, 0)
                            if result:
                                print('六号码对正完毕，左侧移对正七号码')
                                ID += 1
                                L_move2(4)
                                go_fast2(2)
                                go_fast1(1)
                                time.sleep(0.5)
                                go_fast2(2)
                    elif marker[0] == 7:
                        if ID == 7:
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.06, 0.10, 0)
                            if result:
                                print('七号码对正完毕，右侧移反向对正一号码')
                                R_move2(3)
                                R_move2(1)
                                R_move2(2)
                                go_fast2(2)
                    elif marker[0] == 1:
                        result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.1, 0.0, 180,
                                             theta_threshold=25)
                        if result:
                            print('一号码对正完毕，前进抓取海绵块')
                            go_fast2(2)
                            ID = 0
                            level = "start_box"
            time.sleep(0.1)