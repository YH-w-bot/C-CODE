import cv2
import numpy as np

# 初始化摄像头
cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

# ---------------------- 颜色HSV范围（根据你这张图校准） ----------------------
# 绿色海绵（保留你原来的参数）
lower_green = np.array([40, 100, 50])
upper_green = np.array([60, 255, 200])

# 橙色海绵（根据当前灯光/颜色校准的最优值）
lower_orange = np.array([0, 154, 108])
upper_orange = np.array([179, 255, 255])

while True:
    # 读取摄像头画面
    ret, frame = cap.read()
    if not ret:
        print("无法读取摄像头画面")
        break

    # 转换到HSV空间
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    # 生成颜色掩膜
    mask_green = cv2.inRange(hsv, lower_green, upper_green)
    mask_orange = cv2.inRange(hsv, lower_orange, upper_orange)

    # 降噪处理（开运算+闭运算，去除噪点并填充空洞）
    kernel = np.ones((5, 5), np.uint8)
    mask_green = cv2.morphologyEx(mask_green, cv2.MORPH_OPEN, kernel)
    mask_green = cv2.morphologyEx(mask_green, cv2.MORPH_CLOSE, kernel)
    mask_orange = cv2.morphologyEx(mask_orange, cv2.MORPH_OPEN, kernel)
    mask_orange = cv2.morphologyEx(mask_orange, cv2.MORPH_CLOSE, kernel)
    print(mask_green)

    # 找轮廓（只找最外层轮廓）
    contours_green, _ = cv2.findContours(mask_green, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contours_orange, _ = cv2.findContours(mask_orange, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    # 处理绿色海绵
    for cnt in contours_green:
        area = cv2.contourArea(cnt)
        if area > 500:  # 过滤小噪点，可根据实际调整
            # 画出轮廓（贴合物体形状，支持斜放/不规则）
            cv2.drawContours(frame, [cnt], -1, (0, 255, 0), 2)
            # 计算外接矩形，用于标注文字
            x, y, w, h = cv2.boundingRect(cnt)
            cv2.putText(frame, "Green", (x, y - 10), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            # 输出中心点坐标（方便后续对接机器人）
            center_x = int(x + w/2)
            center_y = int(y + h/2)
            print(f"Green Center: ({center_x}, {center_y})")

    # 处理橙色海绵
    for cnt in contours_orange:
        area = cv2.contourArea(cnt)
        if area > 500:  # 过滤小噪点，可根据实际调整
            # 画出轮廓（贴合物体形状，支持斜放/不规则）
            cv2.drawContours(frame, [cnt], -1, (0, 165, 255), 2)
            # 计算外接矩形，用于标注文字
            x, y, w, h = cv2.boundingRect(cnt)
            cv2.putText(frame, "Orange", (x, y - 10), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2)
            # 输出中心点坐标（方便后续对接机器人）
            center_x = int(x + w/2)
            center_y = int(y + h/2)
            print(f"Orange Center: ({center_x}, {center_y})")

    # 显示画面
    cv2.imshow("Color Detection", frame)
    cv2.imshow("Mask Green", mask_green)
    cv2.imshow("Mask Orange", mask_orange)

    # 按 'q' 键退出
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

# 释放资源
cap.release()
cv2.destroyAllWindows()