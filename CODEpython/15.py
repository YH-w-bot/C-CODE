import cv2
import numpy as np

# 打开摄像头
cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

# 这块绿色海绵的 HSV 范围
lower_green = np.array([40, 100, 50])
upper_green = np.array([60, 255, 200])

while True:
    ret, frame = cap.read()
    if not ret:
        print("无法读取摄像头画面")
        break

    # 转 HSV 空间
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    
    # 生成海绵颜色的掩膜
    mask = cv2.inRange(hsv, lower_green, upper_green)
    
    # 降噪处理（去除小噪点）
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    # 找轮廓
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    for cnt in contours:
        # 1. 面积过滤：只保留足够大的轮廓（排除噪点）
        if cv2.contourArea(cnt) > 1000:
            # 2. 形状过滤：近似为四边形（海绵是方形）
            approx = cv2.approxPolyDP(cnt, 0.04 * cv2.arcLength(cnt, True), True)
            if len(approx) == 4:
                # 画框并计算中心坐标
                x, y, w, h = cv2.boundingRect(cnt)
                cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 255, 0), 2)
                center_x = x + w // 2
                center_y = y + h // 2
                print(f"✅ 海绵识别成功！中心坐标: ({center_x}, {center_y})")

    # 显示画面和掩膜
    cv2.imshow("海绵识别画面", frame)
    cv2.imshow("海绵颜色掩膜", mask)

    # 按 'q' 键退出
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
