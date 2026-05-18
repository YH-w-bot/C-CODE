import cv2
import numpy as np

def nothing(x):
    pass

cap = cv2.VideoCapture(0)
cv2.namedWindow("Trackbar")
cv2.createTrackbar("LH", "Trackbar", 8, 179, nothing)
cv2.createTrackbar("UH", "Trackbar", 22, 179, nothing)
cv2.createTrackbar("LS", "Trackbar", 140, 255, nothing)
cv2.createTrackbar("US", "Trackbar", 255, 255, nothing)
cv2.createTrackbar("LV", "Trackbar", 110, 255, nothing)
cv2.createTrackbar("UV", "Trackbar", 230, 255, nothing)

while True:
    ret, frame = cap.read()
    if not ret: break
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    lh = cv2.getTrackbarPos("LH", "Trackbar")
    uh = cv2.getTrackbarPos("UH", "Trackbar")
    ls = cv2.getTrackbarPos("LS", "Trackbar")
    us = cv2.getTrackbarPos("US", "Trackbar")
    lv = cv2.getTrackbarPos("LV", "Trackbar")
    uv = cv2.getTrackbarPos("UV", "Trackbar")
    mask = cv2.inRange(hsv, np.array([lh,ls,lv]), np.array([uh,us,uv]))
    cv2.imshow("Mask", mask)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break
cap.release()
cv2.destroyAllWindows()