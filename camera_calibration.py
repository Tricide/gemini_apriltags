import numpy as np
import cv2
import glob

# SETTINGS
CHECKERBOARD = (7, 10) # Interior corners (Width-1, Height-1)
SQUARE_SIZE = 0.020   # The size of one square in meters (e.g., 0.025 for 25mm)
CAMERA_PATH = "/dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._Arducam_OV9281_USB_Camera_UC762-video-index0"

# Stop criteria for refining corner detection
criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

# Prepare object points (0,0,0), (1,0,0) ... based on square size
objp = np.zeros((CHECKERBOARD[0] * CHECKERBOARD[1], 3), np.float32)
objp[:, :2] = np.mgrid[0:CHECKERBOARD[0], 0:CHECKERBOARD[1]].T.reshape(-1, 2)
objp *= SQUARE_SIZE

objpoints = [] # 3d point in real world space
imgpoints = [] # 2d points in image plane.

cap = cv2.VideoCapture(CAMERA_PATH, cv2.CAP_V4L)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 800)

print("Press 's' to capture a frame, 'q' to finish and calculate.")

while True:
    ret, frame = cap.read()
    if not ret: break
    
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    # Find the chess board corners
    ret_corners, corners = cv2.findChessboardCorners(gray, CHECKERBOARD, None)

    display_frame = frame.copy()
    if ret_corners:
        cv2.drawChessboardCorners(display_frame, CHECKERBOARD, corners, ret_corners)

    cv2.imshow('Calibration', display_frame)
    key = cv2.waitKey(1) & 0xFF
    if key != 255: # 255 means "no key pressed"
        print(f"Key pressed: {key} (Char: {chr(key) if key < 128 else '?'})")
        print(key==ord('s'))
        print(ret_corners)
    
    if key == ord('s') and ret_corners:
        objpoints.append(objp)
        # Refine corners for sub-pixel accuracy
        corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
        imgpoints.append(corners2)
        print(f"Captured frame {len(imgpoints)}")
        
    elif key == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()

# CALCULATION
if len(imgpoints) > 10:
    print("Calculating calibration... please wait.")
    ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(objpoints, imgpoints, gray.shape[::-1], None, None)

    print("\n--- CALIBRATION RESULTS ---")
    print(f"Reprojection Error: {ret}")
    print("\nIntrinsic Matrix (K):")
    print(mtx)
    print("\nDistortion Coefficients (D):")
    print(dist)
    
    print("\nCopy these into your C++ Localizer:")
    print(f"info.fx = {mtx[0,0]};")
    print(f"info.fy = {mtx[1,1]};")
    print(f"info.cx = {mtx[0,2]};")
    print(f"info.cy = {mtx[1,2]};")
else:
    print("Not enough frames captured. Try to get at least 15-20 frames.")