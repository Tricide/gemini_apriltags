import cv2

def scan_cameras():
    print("Scanning for cameras... (Checking indices 0-10)")
    for i in range(10):
        # We try CAP_DSHOW first as it is standard for Windows USB
        cap = cv2.VideoCapture(i, cv2.CAP_DSHOW)
        if cap.isOpened():
            backend = cap.getBackendName()
            # Try to grab one frame to confirm it's actually working
            ret, frame = cap.read()
            if ret:
                print(f"Index {i}: [WORKING] - Backend: {backend}")
            else:
                print(f"Index {i}: [PRESENT BUT NO SIGNAL] - Backend: {backend}")
            cap.release()
        else:
            # If DSHOW fails, try the default backend
            cap = cv2.VideoCapture(i)
            if cap.isOpened():
                print(f"Index {i}: [FOUND WITH DEFAULT BACKEND]")
                cap.release()

if __name__ == "__main__":
    scan_cameras()