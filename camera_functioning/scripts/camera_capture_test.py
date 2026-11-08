
import requests
import time
from pathlib import Path
from datetime import datetime

# ESP32 camera address
CAMERA_URL = "http://100.70.98.151/capture"

# Save images in a local folder
folder = Path("camera_images")
folder.mkdir(exist_ok=True)

# Disable proxy settings
session = requests.Session()
session.trust_env = False

print("Starting camera capture...")
print("Press Ctrl+C to stop.")

try:
    while True:
        start = time.monotonic()

        try:
            response = session.get(CAMERA_URL, timeout=10)
            response.raise_for_status()

            image = response.content

            if not (image.startswith(b"\xff\xd8") and
                    image.endswith(b"\xff\xd9")):
                raise ValueError("Received data is not a valid JPEG")

            timestamp = datetime.now().strftime(
                "%Y%m%d_%H%M%S_%f"
            )

            filename = folder / f"image_{timestamp}.jpg"
            filename.write_bytes(image)

            print(f"Saved: {filename}")

        except requests.RequestException as e:
            print(f"Connection error: {e}")

        except ValueError as e:
            print(f"Image error: {e}")

        elapsed = time.monotonic() - start
        time.sleep(max(0, 5 - elapsed))

except KeyboardInterrupt:
    print("\nCapture stopped.")

finally:
    session.close()
