
import cv2
import numpy as np
import requests
import time
from pathlib import Path
from datetime import datetime

# ------------------------------------------
# CAMERA SETTINGS
# ------------------------------------------

CAMERA_URL = "http://100.70.98.151/capture"
CAPTURE_INTERVAL = 5  # seconds

SAVE_FOLDER = Path("camera_images")
SAVE_FOLDER.mkdir(exist_ok=True)

CANNY_LOW = 50
CANNY_HIGH = 150
MIN_CONTOUR_AREA = 100

session = requests.Session()
session.trust_env = False

# ------------------------------------------
# CAPTURE IMAGE FROM ESP32
# ------------------------------------------

def capture_image():
    response = session.get(CAMERA_URL, timeout=10)
    response.raise_for_status()

    data = np.frombuffer(response.content, np.uint8)
    image = cv2.imdecode(data, cv2.IMREAD_COLOR)

    if image is None:
        raise RuntimeError("Invalid camera image")

    return image

# ------------------------------------------
# IMAGE PROCESSING
# ------------------------------------------

def process_image(image):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)

    edges = cv2.Canny(
        blurred,
        CANNY_LOW,
        CANNY_HIGH
    )

    contours, _ = cv2.findContours(
        edges,
        cv2.RETR_LIST,
        cv2.CHAIN_APPROX_SIMPLE
    )

    output = image.copy()

    for contour in contours:
        if cv2.contourArea(contour) < MIN_CONTOUR_AREA:
            continue

        cv2.drawContours(
            output,
            [contour],
            -1,
            (0, 255, 0),
            2
        )

    return edges, output

# ------------------------------------------
# DISPLAY
# ------------------------------------------

def resize_display(image, max_width=1000):
    h, w = image.shape[:2]

    if w <= max_width:
        return image

    scale = max_width / w

    return cv2.resize(
        image,
        None,
        fx=scale,
        fy=scale,
        interpolation=cv2.INTER_AREA
    )

# ------------------------------------------
# MAIN LOOP
# ------------------------------------------

print("Starting ESP32 camera + OpenCV")
print("Press Q to quit.")

try:
    next_capture = time.monotonic()

    while True:

        if time.monotonic() >= next_capture:
            start = time.monotonic()

            try:
                # 1. Request image from ESP32
                image = capture_image()

                # 2. Process using OpenCV
                edges, detected = process_image(image)

                # 3. Save original image
                timestamp = datetime.now().strftime(
                    "%Y%m%d_%H%M%S_%f"
                )

                filename = SAVE_FOLDER / f"image_{timestamp}.jpg"
                cv2.imwrite(str(filename), image)

                # 4. Display results
                cv2.imshow(
                    "ESP32 Camera",
                    resize_display(image)
                )

                cv2.imshow(
                    "Canny Edges",
                    resize_display(edges)
                )

                cv2.imshow(
                    "Detected Contours",
                    resize_display(detected)
                )

                print(f"Captured: {filename}")

            except Exception as e:
                print(f"Capture error: {e}")

            next_capture = start + CAPTURE_INTERVAL

        # Keep OpenCV windows responsive
        if cv2.waitKey(30) & 0xFF == ord("q"):
            break

        time.sleep(0.01)

except KeyboardInterrupt:
    pass

finally:
    session.close()
    cv2.destroyAllWindows()
    print("Camera stopped.")
