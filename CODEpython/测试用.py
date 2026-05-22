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


#定义一些参数
Chest_img = None
ChestOrg = None

marker = None   

chest_circle_x = None
chest_circle_y = None
Debug = 0

# 不同色块的hsv范围
color_range = {
    'green': [( 35 , 40 , 40 ),( 77 , 255 , 255 )],
    'orange': [( 0 , 154 , 108 ),( 15 , 255 , 255 )]
}



# ******************************************动作函数***********************************************
#放下箱子
def Box_Down(n):   
    for i in range (0,n):
        base_action.action("PutCubeDown")
        time.sleep(0.5)

#后退
def Box_Back(n):
    for i in range (0,n):
            base_action.action("BoxBack1Run")
            time.sleep(0.5)
def Box_Back1(n):
    for i in range (0,n):
            base_action.action("BoxBack2-1")
            time.sleep(0.5)
def Back2(n):
    for i in range (0,n):
            base_action.action("Back2Run")
            time.sleep(0.5)
def Back1(n):
    for i in range (0,n):
            base_action.action("Back1Run")
            time.sleep(0.5)

#前进#
def go_fast(n):   #快速前进一步
    for i in range (0,n):
        base_action.action("Forwalk01")
        time.sleep(0.5)
def go_fast1(n):   #快速前进一步
    for i in range (0,n):
        base_action.action("FastForward1s")
        time.sleep(0.5)
def go_fast2(n):   #快速前进两步
    for i in range (0,n):
        base_action.action("FastForward2s")
        time.sleep(0.5)
def go_fast3(n):   #快速前进三步
    for i in range (0,n):
        base_action.action("FastForward3s")
        time.sleep(0.5)
def box_go(n):
    for i in range (0,n):
        base_action.action("BoxForward02")
        time.sleep(0.5)
def box_go1(n):    #抱着箱子前进一步
    for i in range (0,n):
        base_action.action("BoxForward1s")
        time.sleep(1)
def box_go2(n):     #抱着箱子前进两步
    for i in range (0,n):
        base_action.action("BoxForward2s")
        time.sleep(1)
def box_go3(n):     #抱着箱子前进三步
    for i in range (0,n):
        base_action.action("BoxForward3s")
        time.sleep(1)


#侧移#
def L_move1 (n):           #左侧移
    for i in  range (0,n):
        base_action.action ("Left02move")
        print('左移1.5cm')
        time.sleep(0.5)
def L_move2 (n):           #左侧移
    for i in  range (0,n):
        base_action.action('move_left')
        time.sleep(0.5)
def BoxL_move1 (n):           #左侧移  
    for i in  range (0,n):
        base_action.action ("BoxLeft1")
        time.sleep(1)
def BoxL_move2 (n):           #左侧移
    for i in  range (0,n):
        base_action.action('Box_move_left')
        time.sleep(1)
def R_move1 (n):           #右侧移  
    for i in  range (0,n):
        base_action.action ("Right02move")
        time.sleep(0.5)
def R_move2 (n):           #右侧移  
    for i in  range (0,n):
        base_action.action('move_right')
        time.sleep(0.5)
def BoxR_move1 (n):           #右侧移 
    for i in  range (0,n):
        base_action.action ("BoxRight1")
        time.sleep(1)
def BoxR_move2 (n):           #右侧移 
    for i in  range (0,n):
        base_action.action('Box_move_right')
        time.sleep(1)

#转向#
def L_turn1 (n):           #左转  左转7°
    for i in  range (0,n):
        base_action.action("turn003L")
        time.sleep(0.5)
def L_turn2 (n):
    for i in range (0,n):
        base_action.action("LeftTurn1s")
        time.sleep(0.5)
def BoxL_turn1(n):           #左转 
    for i in  range (0,n):
        base_action.action("BoxTurnL1")
        time.sleep(1)
def BoxL_turn2(n):           #左转 
    for i in  range (0,n):
        base_action.action("BoxLeftTurn1s")
        time.sleep(1)
def R_turn1 (n):           #右转 
    for i in  range (0,n):
        base_action.action("turn003R")
        time.sleep(0.5)
def R_turn2 (n):           #右转 
    for i in  range (0,n):
        base_action.action("RightTurn1s")
        time.sleep(0.5)
def BoxR_turn1 (n):           #右转
    for i in  range (0,n):
        base_action.action("BoxTurnR1")
        time.sleep(1)
def BoxR_turn2 (n):           #右转
    for i in  range (0,n):
        base_action.action("BoxRightTurn1s")
        time.sleep(1)


#获取图像
def get_img():
    global Chest_img,ChestOrg
    global ret
    image_reader_chest = ImgConverter()
    while True:
        ret, ChestOrg = image_reader_chest.chest_image()
        time.sleep(0.3)
        if ChestOrg is not None:
            Chest_img = ChestOrg
            time.sleep(0.05)
            #Chest_img = cv2.flip(Chest_img, 1)
        else:
            time.sleep(0.3)
            print("暂时未获取到图像")
th2 = threading.Thread(target=get_img)
th2.setDaemon(True)
th2.start()

#查找方块
#查找海绵（替换原来的find_box函数）
def find_box(img,color_name,color_choose):
    global chest_circle_x, chest_circle_y
    if img is None:
        print('等待获取图像中...')
        time.sleep(0.3)
    else:
        # 转换到HSV空间
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        
        # 根据颜色名称选择HSV范围（这里使用绿色海绵的范围）
        # 如果color_name不同，可以添加更多颜色范围
        if color_name == 'green':
            lower = np.array([40, 100, 50])
            upper = np.array([60, 255, 200])
            print('正在寻找绿色海绵')
        elif color_name == 'orange':
            lower = np.array([0, 154, 108])
            upper = np.array([179, 255, 255])
            print('正在寻找橙色海绵')
        else:
            # 可以在这里添加其他颜色的范围
            print(f'未定义的颜色: {color_name}')
            return
        
        # 生成海绵颜色的掩膜
        mask = cv2.inRange(hsv, lower, upper)
        
        # 降噪处理（去除小噪点）
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        
        # 找轮廓
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        if len(contours) != 0:
            area = []
            valid_contours = []
            
            for cn in contours:
                contour_area = math.fabs(cv2.contourArea(cn))
                
                # 面积过滤：只保留足够大的轮廓（排除噪点）
                if contour_area > 1000:
                    # 形状过滤：近似为四边形（海绵是方形）
                    approx = cv2.approxPolyDP(cn, 0.04 * cv2.arcLength(cn, True), True)
                    # if len(approx) == 4:
                    area.append(contour_area)
                    valid_contours.append(cn)
            
            if len(valid_contours) != 0:
                max_index = np.argmax(area)
                # 使用boundingRect获取矩形框和中心坐标
                x, y, w, h = cv2.boundingRect(valid_contours[max_index])
                chest_circle_x = x + w // 2
                chest_circle_y = y + h // 2
                
                # 绘制矩形框和中心圆点
                cv2.rectangle(img, (x, y), (x+w, y+h), (0, 255, 0), 2)
                cv2.circle(img, (int(chest_circle_x), int(chest_circle_y)), 5, (0, 0, 255), -1)
                
                print('A','x=',chest_circle_x,'y=',chest_circle_y)
                
                if Debug:
                    # cv2.imwrite('image.png',img)
                    cv2.imshow("Box", img)
                    cv2.waitKey(2000)
            else:
                print('未找到符合条件的四边形海绵')
            return color_choose
        else:
            print('正在寻找目标')
            color_choose = not color_choose
            return color_choose

#搬箱子
def goto_box():
    global level, ID
    if chest_circle_x is None :
        L_turn1(1)
        print('等待中获取坐标中...')
        time.sleep(0.3)
    else:
        if chest_circle_x < 275:
            print("正在左侧移 ",chest_circle_x)
            base_action.action("Left3move")
            time.sleep(0.5)
        elif chest_circle_x < 295: 
            print("正在左侧移 ",chest_circle_x)
            base_action.action("Left02move")
            time.sleep(0.5)
        elif chest_circle_x > 365:    
            print("正在右侧移 ",chest_circle_x)
            base_action.action("Right3move")
            time.sleep(0.5)
        elif chest_circle_x > 345:    
            print("正在右侧移 ",chest_circle_x)
            base_action.action("Right02move")
            time.sleep(0.5)
        else:
            if chest_circle_y < 380:  
                print("前进",chest_circle_y)
                base_action.action("FastForward1s")
                time.sleep(0.5)
            # elif chest_circle_y >= 340:  
            #    print("后退",chest_circle_y)
            #    base_action.action("Back1Run")
            #    time.sleep(0.5)
            else:
                # go_fast(1)
                print("开始抱箱子")
                base_action.action("Forwalk01")
                base_action.action("GrabCube")
                base_action.action("LiftCubeUp")
                level = "end_box"


# ***************************************tag对正****************************************
def turn_to_tag(dis_x, dis_y, theta, x_offset=0, y_offset=0, theta_offset=0, x_threshold=0.03, y_threshold=0.02, theta_threshold=5):
    is_turn_done = False
    check_flag = 0

    x_error = dis_x-x_offset
    y_error = dis_y-y_offset
    theta_error = theta-theta_offset
    print("ID:", marker[0], "dis_x:", dis_x, "dis_y:", dis_y, "theta:", theta, "theta_offset", theta_offset)
    print("x_error:", x_error, "y_error:", y_error, "theta_error:", theta_error)
    

    # 不偏离赛道
    if step == 1:
        if (x_error < x_threshold-0.05):
            print("后退",x_error, " < ", x_threshold-0.05)
            Box_Back(1)

        elif (theta_error+theta_threshold > 45):
            print("1左转身", theta_error, " > ", 14+theta_threshold)
            BoxL_turn2(1)
        elif (theta_error-theta_threshold < -45):
            print("1右转身", theta_error, " < ", -14-theta_threshold)
            BoxR_turn2(1)
        
        # 左右平移
        elif (y_error > y_threshold+0.05):
            print("1左移动", y_error, " > ", y_threshold)
            BoxL_move2(1)
        elif (y_error < -y_threshold-0.05):
            print("1右移动 ", y_error," < ", -y_threshold)
            BoxR_move2(1)

        # 快速靠近标签
        elif (x_error > x_threshold+0.2):
            print("向前靠近标签", x_error, " > ", x_threshold+0.12)
            box_go2(1)

        # 方向平行与标签
        elif (theta_error > theta_threshold+5):
            print("2左转 ", theta_error, " > ", theta_threshold)
            BoxL_turn1(1)
        elif (theta_error < -theta_threshold-5):
            print("2右转 ", theta_error, " < ", theta_threshold)
            BoxR_turn1(1)

        # 精确调整左右平移
        elif (y_error > y_threshold+0.05):
            print("1左移动", y_error, " > ", y_threshold)
            BoxL_move1(1)
        elif (y_error < -y_threshold-0.05):
            print("1右移动 ", y_error," < ", -y_threshold)
            BoxR_move1(1)

        # 靠近标签
        elif (x_error > x_threshold+0.12):
            print("向前靠近标签", x_error, " > ", x_threshold+0.08)
            box_go1(1)
        elif (x_error > x_threshold+0.06):
            print("向前靠近标签", x_error, " > ", x_threshold+0.06)
            box_go(1)
        else:    
            is_turn_done = True 

         
    elif step == 2:
        if (theta_error+theta_threshold > 35):
            print("1左转身", theta_error, " > ", 14+theta_threshold)
            L_turn2(1)
        elif (theta_error-theta_threshold < -35):
            print("1右转身", theta_error, " < ", -14-theta_threshold)
            R_turn2(1)
        
        # 左右平移
        elif (y_error > y_threshold+0.05):
            print("1左移动", y_error, " > ", y_threshold)
            L_move2(1)
        elif (y_error < -y_threshold-0.05):
            print("1右移动 ", y_error," < ", -y_threshold)
            R_move2(1)

        # 快速靠近标签
        elif (x_error > x_threshold+0.2):
            print("向前靠近标签", x_error, " > ", x_threshold+0.12)
            go_fast2(1)

        # 方向平行与标签
        elif (theta_error > theta_threshold+0.05):
            print("2左转 ", theta_error, " > ", theta_threshold)
            L_turn1(1)
        elif (theta_error < -theta_threshold-0.05):
            print("2右转 ", theta_error, " < ", theta_threshold)
            R_turn1(1)

        # 精确调整左右平移
        elif (y_error > y_threshold+0.05):
            print("1左移动", y_error, " > ", y_threshold)
            L_move1(1)
        elif (y_error < -y_threshold-0.05):
            print("1右移动 ", y_error," < ", -y_threshold)
            R_move1(1)

        # 靠近标签
        elif (x_error > x_threshold+0.12):
            print("向前靠近标签", x_error, " > ", x_threshold+0.08)
            go_fast1(1)
        elif (x_error > x_threshold+0.06):
            print("向前靠近标签", x_error, " > ", x_threshold+0.06)
            go_fast(1)
        else:    
            is_turn_done = True 

    return is_turn_done


if __name__ == '__main__':
    rospy.init_node('image_listener')   #ROS节点初始化
    Tag = TagConverter()
    time.sleep(0.5)
    ID = 0      
    step = 1
    level = "start_box"
    time.sleep(5)
    while ChestOrg is None:
        print('wite')
        time.sleep(0.1)

    print('启动')
    color_name = ["green", "orange"]
    color_choose = False
    # go_fast2(1)

    while not rospy.is_shutdown():
        if ID == 0:  #搬箱子
            if level == "start_box":
                print(color_name[int(bool(color_choose))])
                print(color_choose)
                color_choose = find_box(Chest_img, color_name[int(color_choose)], color_choose)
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
                #elif (ID == 1 and level == "start_moving") or ID == 2 or ID == 3 or ID == 4 or (ID == 5 and step == 1):
                    #print("抱着箱子后退")
                    #Box_Back(1)
                elif (ID == 5 and step == 2 and level == "start_moving"):
                    print("右转")
                    R_turn2(1)
                # elif (ID == 6) or (ID == 7) or (ID == 5 and step == 2 and level == "reverse_moving"):
                #     print("后退")
                #     Back2(1)
                              
            else:
                robot_tag_x = marker[1]
                robot_tag_y = marker[2]
                tag_yaw = marker[3] + 90 # artag 正方向与机器人正方向对齐

                if step == 1:
                    if marker[0] == 1:
                        if ID == 1:
                            level = "start_moving"
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.08 , 0.0 , 2)
                            if result == True:
                                print('一号码对正完毕，前进对正二号码')
                                ID += 1
                                box_go2(2)
                        else:
                            print("前进")
                            box_go2(2)
                            BoxR_move2(3)

                    elif marker[0] == 2:
                        if ID == 2:
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.08 , 0.05 , 2)
                            if result == True:
                                print('二号码对正完毕，右侧移对正三号码')
                                ID += 1
                                BoxR_move2(2)
                                BoxL_turn1(1)
                                box_go1(1)
                                BoxL_turn1(1)
                        else:
                            print("右移")
                            BoxR_move2(1)
                            BoxL_turn1(1)

                    elif marker[0] == 3:
                        if ID == 3:
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.08 , 0.05 , 2)
                            if result == True:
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
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.12 , -0.1 , 0)
                            if result == True:
                                print('四号码对正完毕，左移对正五号码')
                                ID += 1
                                BoxL_move2(3)
                        else:
                            print("左移")
                            BoxL_move2(1)
                            box_go1(1)

                    elif marker[0] == 5:
                        if ID == 5:
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.12 , 0.0 , 0)
                            if result == True:
                                print('五号码对正完毕，前进至大本营并放下海绵块')
                                box_go2(3)
                                Box_Down(1)
                                R_turn2(3)
                                step = 2
            
                elif step == 2:
                    #反方向
                    if marker[0] == 5:
                        result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.12 , 0.0 , 180)#5号为反方向
                        level = "reverse_moving"
                        if result == True:
                            print('五号码对正完毕，左侧移对正六号码')
                            ID += 1
                            go_fast2(1)
                            go_fast1(2)
                    elif marker[0] == 6:
                        if ID == 6:
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.12, -0.1 , 0)
                            if result == True:
                                print('六号码对正完毕，左侧移对正七号码')
                                ID += 1
                                L_move2(4)
                                go_fast2(2)
                                go_fast3(1)
                                go_fast1(2)
                                time.sleep(0.5)
                    elif marker[0] == 7:
                        if ID == 7:
                            result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.12 , 0.10 , 0)
                            if result == True:
                                print('七号码对正完毕，右侧移反向对正一号码')
                                R_move2(5)
                    elif marker[0] == 1:
                        result = turn_to_tag(robot_tag_x, robot_tag_y, tag_yaw, 0.12 , 0.0 , 180)#1号为反方向
                        if result == True:
                            print('一号码对正完毕，前进抓取海绵块')
                            go_fast2(2)
                            ID = 0
                            level = "start_box"
            time.sleep(0.1)
