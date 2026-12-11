"""ME470 integrated green-slot camera, piezo TCP, and MECA500 control.

Install: python -m pip install opencv-python numpy requests
    python ME470_integrated_camera_robot_green_slot.py --calibrate
    python ME470_integrated_camera_robot_green_slot.py --monitor
    python ME470_integrated_camera_robot_green_slot.py --measure
    python ME470_integrated_camera_robot_green_slot.py --robot           # preview
    python ME470_integrated_camera_robot_green_slot.py --robot --execute

Image calibration marks a green-slot mount ROI, slot anchor, chip reference,
slot width, and approximate slot-plane mm/pixel scale. The camera uses /capture
by default or optional --source stream. It does not establish a pixel-to-world
robot Jacobian. --robot --execute runs an operator-approved fixed-pose pick/place
sequence; --manual-xy optionally accepts SMALL USER-SPECIFIED world XY steps at
P3, rechecks the image, and propagates them to P4 and the P3 retract. No
camera-derived XY movement is applied. This is not insertion safety validation.
"""
import argparse
import json
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import requests

CAMERA_IP = '172.16.106.250'
CAPTURE_URL = f'http://{CAMERA_IP}/capture'
STREAM_URL = f'http://{CAMERA_IP}:81/stream'
OUT = Path(__file__).resolve().parent / 'ME470_Green_Slot_Calibrated'
CAL = OUT / 'green_slot_calibration.json'
TEMPLATE = OUT / 'green_slot_mount_template.png'
WINDOW = 'ME470 | Green slot alignment'
CAPTURE_INTERVAL_S = 5.0
SEARCH_RADIUS_PX = 130
MIN_MATCH = 0.70
MIN_MATCH_MARGIN = 0.012
MAX_JUMP_PX = 70
TOLERANCE_PX = 5.0


def still_image(url=CAPTURE_URL):
    # Only fresh HTTP stills: no obsolete buffered stream frames.
    r = requests.get(url, timeout=(5, 15), headers={'Cache-Control':'no-cache'})
    r.raise_for_status()
    img = cv2.imdecode(np.frombuffer(r.content, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError(f'Camera response was not a decodable JPEG ({r.status_code})')
    return img


class StreamSource:
    def __init__(self, url=STREAM_URL):
        self.resp = requests.get(url, stream=True, timeout=(5, 12))
        self.resp.raise_for_status()
        self.iter = self.resp.iter_content(chunk_size=8192)
        self.buf = bytearray()

    def read(self):
        # Stop after the first decodable complete image; reconnect on network issues.
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            data = next(self.iter)
            self.buf.extend(data)
            while True:
                i = self.buf.find(b'\xff\xd8')
                if i == -1:
                    if len(self.buf) > 1: del self.buf[:-1]
                    break
                if i: del self.buf[:i]
                j = self.buf.find(b'\xff\xd9', 2)
                if j == -1:
                    if len(self.buf) > 6_000_000: self.buf.clear()
                    break
                jpeg = bytes(self.buf[:j+2]); del self.buf[:j+2]
                frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                if frame is not None: return frame
        raise TimeoutError('No JPEG received from stream')

    def close(self): self.resp.close()


def acquire(source):
    if source == 'capture': return still_image()
    stream = StreamSource()
    try: return stream.read()
    finally: stream.close()


def scaled_preview(frame, limit=(1200, 800)):
    h, w = frame.shape[:2]
    s = min(1.0, limit[0]/w, limit[1]/h)
    if s == 1.0: return frame.copy(), 1.0
    return cv2.resize(frame, (int(round(w*s)), int(round(h*s))), interpolation=cv2.INTER_AREA), s


def choose_roi(frame, title):
    preview, factor = scaled_preview(frame)
    cv2.namedWindow(title, cv2.WINDOW_NORMAL)
    roi = cv2.selectROI(title, preview, showCrosshair=True, fromCenter=False)
    cv2.destroyWindow(title)
    x,y,w,h = [int(round(z/factor)) for z in roi]
    H,W = frame.shape[:2]
    x,y = max(0,x),max(0,y)
    w,h = min(w,W-x),min(h,H-y)
    if w < 25 or h < 25: raise RuntimeError('ROI missing/too small. Restart calibration.')
    return (x,y,w,h)


def click_points_in_crop(frame, roi, labels):
    x,y,w,h = roi
    cropped = frame[y:y+h, x:x+w]
    # Max 5x enlargement, bounded for screens.
    zoom = min(5.0, 950/w, 750/h)
    zoom = max(0.5, zoom)
    size = (int(round(w*zoom)), int(round(h*zoom)))
    points = []
    title = 'Zoomed ROI | Click '+', '.join(labels)+' | ENTER accept | R reset | ESC cancel'
    cv2.namedWindow(title, cv2.WINDOW_NORMAL)
    def on_mouse(event, mx, my, flags, userdata):
        if event == cv2.EVENT_LBUTTONDOWN and len(points) < len(labels):
            px = np.clip(x + mx/zoom, x, x+w-1)
            py = np.clip(y + my/zoom, y, y+h-1)
            points.append((float(px), float(py)))
    cv2.setMouseCallback(title, on_mouse)
    try:
        while True:
            view = cv2.resize(cropped, size, interpolation=cv2.INTER_NEAREST if zoom > 1 else cv2.INTER_AREA)
            for i,(px,py) in enumerate(points):
                p = (int(round((px-x)*zoom)), int(round((py-y)*zoom)))
                cv2.drawMarker(view, p, (0,255,255), cv2.MARKER_CROSS, 26, 2)
                cv2.putText(view, labels[i], (min(view.shape[1]-70,p[0]+8),max(16,p[1]-8)), cv2.FONT_HERSHEY_SIMPLEX,.45,(0,255,255),1)
            cv2.imshow(title, view)
            key=cv2.waitKey(25)&255
            if key in (13,10) and len(points)==len(labels): return points
            if key in (ord('r'), 8): points.clear()
            if key in (27, ord('q')): raise RuntimeError('Point selection cancelled')
    finally: cv2.destroyWindow(title)


def edge_map(bgr):
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (3,3), 0)
    # Use edge response so moderate exposure/brightness changes do not break tracking.
    edges = cv2.Canny(gray, 35, 100)
    return edges


def tracking_map(bgr, mode):
    """Single-channel feature maps for fixture tracking.

    'edges': geometric edges, suitable for well-focused fixtures.
    'green': green contrast, useful when soft/blurred boundaries defeat Canny.
    """
    if mode == 'edges':
        return edge_map(bgr)
    if mode == 'green':
        # Green is low in Lab 'a'; invert for a positive green response.
        # This remains sensitive to shape even if fixture has no fine texture.
        lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
        a = lab[:, :, 1]
        return cv2.GaussianBlur(255 - a, (5, 5), 0)
    raise ValueError(f'Unknown tracking mode: {mode}')


def choose_tracking_mode(roi_bgr):
    edges = edge_map(roi_bgr)
    density = float(np.count_nonzero(edges)) / edges.size
    green = tracking_map(roi_bgr, 'green')
    green_std = float(np.std(green))
    if 0.012 <= density <= 0.50:
        mode = 'edges'
    elif green_std >= 3.0:
        mode = 'green'
    else:
        raise RuntimeError(
            f'ROI has no usable structure: edge density={density:.4f}, '
            f'green contrast std={green_std:.2f}. '
            'Include the slot opening AND a visible green-to-background boundary '
            '(or adjacent stationary screw/fixture edge); avoid a solid green patch. '
            'Improve focus/lighting if boundaries are invisible.'
        )
    print(f'Tracking: {mode} | edge density={density:.4f} | '
          f'green contrast std={green_std:.2f}')
    return mode, tracking_map(roi_bgr, mode)


def template_match(frame, template, origin, radius, mode="edges"):
    H,W = frame.shape[:2]
    th,tw = template.shape
    px,py = origin
    left = max(0, int(round(px-radius)))
    top = max(0, int(round(py-radius)))
    right = min(W, int(round(px+tw+radius)))
    bottom = min(H, int(round(py+th+radius)))
    search=tracking_map(frame[top:bottom,left:right], mode)
    if search.shape[0]<th or search.shape[1]<tw:
        raise RuntimeError('Tracking search region is too small')
    response=cv2.matchTemplate(search,template,cv2.TM_CCOEFF_NORMED)
    _, score, _, pos = cv2.minMaxLoc(response)
    if not np.isfinite(score): raise RuntimeError('Invalid template similarity')
    x,y = left+pos[0], top+pos[1]
    # Compare against an alternative non-overlapping peak. A small margin means
    # that multiple places are visually indistinguishable.
    tmp=response.copy()
    px1,py1=pos
    exclusion_x=max(6,tw//3); exclusion_y=max(6,th//3)
    tmp[max(0,py1-exclusion_y):min(tmp.shape[0],py1+exclusion_y+1),
        max(0,px1-exclusion_x):min(tmp.shape[1],px1+exclusion_x+1)]=-1.0
    second=float(np.max(tmp)) if tmp.size else -1.0
    return (x,y),float(score),float(score-second)


def calibrate(source):
    OUT.mkdir(exist_ok=True)
    print('No robot movement. Place camera/gripper at the intended inspection pose.')
    print('Keep the green slot and its edges visible. Prefer uniform diffuse lighting.')
    input('Press ENTER to capture image ... ')
    frame = acquire(source)
    print('Image resolution:',frame.shape[1], 'x',frame.shape[0])
    print('Select a tight ROI around GREEN SLOT and stationary fixture details (not uniform green area).')
    print('Include unique screw/edge details, but EXCLUDE gripper/chip if they can move in image.')
    mount_roi = choose_roi(frame, 'Select STATIONARY green-slot fixture template ROI | ENTER')
    x,y,w,h=mount_roi
    match_mode, template_map = choose_tracking_mode(frame[y:y+h,x:x+w])
    print('Click ACTUAL green slot center on zoomed region, then ENTER.')
    slot_center=click_points_in_crop(frame,mount_roi,['SLOT center'])[0]
    print('Select region around CHIP/jaw insertion center (moving with camera).')
    chip_roi=choose_roi(frame, 'Select CHIP/JAW reference region | ENTER')
    chip_center=click_points_in_crop(frame,chip_roi,['CHIP center'])[0]
    print('Measure the physical GREEN SLOT width using two points on opposite slot edges.')
    print('This measurement assumes the selected edges lie in the same depth plane.')
    print('Use a known physical slot width to calculate approximate mm/pixel.')
    width_choice=True
    pixel_width=None; measured_width=None; mm_per_px=None; width_vector=None
    if width_choice:
        p1,p2=click_points_in_crop(frame,mount_roi,['edge A','edge B'])
        d=np.subtract(p2,p1)
        pixel_width=float(np.linalg.norm(d))
        if pixel_width<3: raise RuntimeError('Slot width clicks must be separated by >=3 pixels')
        measured_width=float(input('Measured physical GREEN SLOT width in mm (e.g. 0.7): ').strip())
        if measured_width<=0: raise ValueError('Width must be positive')
        mm_per_px=measured_width/pixel_width
        width_vector=(d/pixel_width).tolist()
    # Test on baseline. Exact recovery is expected on baseline (not evidence of future reliability).
    origin,score,margin=template_match(frame,template_map,(x,y),min(20,SEARCH_RADIUS_PX),match_mode)
    print(f'Baseline template self-match: score={score:.3f}, margin={margin:.3f}')
    if np.linalg.norm(np.subtract(origin,(x,y)))>2:
        raise RuntimeError('Template cannot be recovered at selected coordinates; choose more distinctive ROI')
    preview=frame.copy()
    cv2.rectangle(preview,(x,y),(x+w,y+h),(255,170,0),2)
    cv2.drawMarker(preview, tuple(map(round,slot_center)),(0,255,0),cv2.MARKER_CROSS,24,2)
    cv2.drawMarker(preview, tuple(map(round,chip_center)),(0,255,255),cv2.MARKER_CROSS,24,2)
    cv2.line(preview,tuple(map(round,slot_center)),tuple(map(round,chip_center)),(0,255,255),1)
    view,_=scaled_preview(preview)
    cv2.namedWindow('Verify slot GREEN / chip YELLOW, press key to close', cv2.WINDOW_NORMAL)
    cv2.imshow('Verify slot GREEN / chip YELLOW, press key to close',view)
    cv2.waitKey(0); cv2.destroyAllWindows()
    if input('Save these points and template? Type YES: ').strip().upper()!='YES':
        print('Cancelled, nothing saved');return
    info={'camera_ip':CAMERA_IP,'frame_shape':list(frame.shape),'mount_roi':list(mount_roi),
          'slot_anchor_in_roi':[slot_center[0]-x,slot_center[1]-y],
          'chip_reference_px':list(chip_center), 'slot_width_px':pixel_width,
          'slot_width_mm':measured_width,'mm_per_px_at_slot':mm_per_px,
          'width_axis_image_xy':width_vector, 'created_at':datetime.now().isoformat(),
          'method':'stationary_green_mount_template_with_user_selected_green_slot_anchor',
          'robot_motion_calibrated':False, 'physical_alignment_verified':False,
          'match_mode':match_mode}
    cv2.imwrite(str(TEMPLATE),template_map)
    CAL.write_text(json.dumps(info,indent=2))
    print('Saved:',CAL,'and',TEMPLATE)
    print('Approx. scale: ', f'{mm_per_px:.6f} mm/pixel at the slot plane')
    print('Image error is meaningful only while the camera/chip relationship remains fixed.')


def overlay(frame, slot, chip, status, score=None, margin=None, mm=None, matchbox=None, age=None):
    view=frame.copy()
    if matchbox is not None:
        x,y,w,h=matchbox
        cv2.rectangle(view,(x,y),(x+w,y+h),(255,170,0),2)
    if slot is not None:
        cv2.drawMarker(view, tuple(map(round,slot)),(0,255,0),cv2.MARKER_CROSS,32,2)
    if chip is not None:
        cv2.drawMarker(view, tuple(map(round,chip)),(0,255,255),cv2.MARKER_CROSS,32,2)
    if slot is not None and chip is not None:
        cv2.line(view,tuple(map(round,slot)),tuple(map(round,chip)),(0,255,255),1)
    dx=dy=None
    if slot is not None and chip is not None:
        dx=float(slot[0]-chip[0]);dy=float(slot[1]-chip[1])
    lines=[status, 'GREEN + = actual green-slot center | YELLOW + = chip reference',
           'Error slot - chip: unknown' if dx is None else f'Error slot - chip: X={dx:+.1f}px  Y={dy:+.1f}px',
           'Image width-axis offset: n/a' if mm is None else f'Approx. cross-slot offset: {mm:+.4f} mm (slot plane)',
           f'Template score: {score:.3f}  margin: {margin:.3f}' if score is not None else 'Template score: unavailable',
           'C: recalibrate | S: save image | Q: exit | Robot commands only in --robot --execute mode']
    scale=max(.35,min(.7,frame.shape[1]/1700))
    panel_h=len(lines)*26+12
    panel=np.full((panel_h,frame.shape[1],3), (17,17,17),dtype=np.uint8)
    for i,line in enumerate(lines):
        color=(0,255,0) if i==0 and status=='IMAGE ALIGNED' else ((0,150,255) if i==0 and status=='IMAGE MISALIGNED' else (220,220,220))
        cv2.putText(panel,line,(10,22+26*i),cv2.FONT_HERSHEY_SIMPLEX,scale,color,1,cv2.LINE_AA)
    result=np.vstack([panel,view])
    return result,dx,dy


def monitor(source, tolerance_px, interval):
    if not CAL.exists() or not TEMPLATE.exists():
        raise RuntimeError('Calibration missing; run --calibrate first')
    cfg=json.loads(CAL.read_text())
    template=cv2.imread(str(TEMPLATE),cv2.IMREAD_GRAYSCALE)
    if template is None:raise RuntimeError('Unable to read template')
    x,y,w,h=cfg['mount_roi']
    anchor=np.array(cfg['slot_anchor_in_roi'],float)
    chip=np.array(cfg['chip_reference_px'],float)
    base=np.array([x,y],float)
    last_origin=base.copy()
    last_good=None
    failures=0
    last_status=None
    latest_display=None
    next_t=0
    OUT.mkdir(exist_ok=True)
    cv2.namedWindow(WINDOW,cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW,1040,780)
    print('CAMERA ONLY. No OPEN/CLOSE or MECA500 motion in this program.')
    print('Slot scale (mm/pixel):', cfg.get('mm_per_px_at_slot'))
    print('Tracking mode:',cfg.get('match_mode','edges'))
    print('Refresh:',interval,'seconds; measuring image alignment, not Z clearance.')
    while True:
        now=time.monotonic()
        if now>=next_t:
            next_t=now+interval
            score=margin=None
            try:
                frame=acquire(source)
                if list(frame.shape)!=list(cfg['frame_shape']):
                    raise RuntimeError(f'Frame resolution changed {list(frame.shape)} vs saved {cfg["frame_shape"]}; recalibrate')
                # Search near last observation but also near originally calibrated position.
                # If locked out after a bad match, expand search to original region.
                center_guess=last_origin if failures<2 else base
                origin,score,margin=template_match(frame,template,center_guess,SEARCH_RADIUS_PX,cfg.get("match_mode","edges"))
                jump=float(np.linalg.norm(np.subtract(origin,last_origin)))
                accepted=score>=MIN_MATCH and margin>=MIN_MATCH_MARGIN and (failures>=2 or jump<=MAX_JUMP_PX)
                if not accepted:
                    failures+=1
                    status=f'SLOT UNCONFIRMED (score={score:.2f}, margin={margin:.3f}, jump={jump:.0f}px)'
                    slot=None
                    matchbox=None
                else:
                    last_origin=np.array(origin,float)
                    slot=last_origin+anchor
                    failures=0
                    matchbox=(int(origin[0]),int(origin[1]),w,h)
                    delta=np.subtract(slot,chip)
                    # Check BOTH image coordinates, never use camera-center as a substitute for chip.
                    status='IMAGE ALIGNED' if np.max(np.abs(delta))<=tolerance_px else 'IMAGE MISALIGNED'
                mm=None
                if slot is not None and cfg.get('mm_per_px_at_slot') is not None:
                    direction=np.array(cfg['width_axis_image_xy'],float)
                    mm=float(np.dot(np.subtract(slot,chip),direction)*cfg['mm_per_px_at_slot'])
                latest_display,dx,dy=overlay(frame,slot,chip,status,score,margin,mm,matchbox)
                if status!=last_status:
                    print(f'{datetime.now():%H:%M:%S} {status}; X={dx}, Y={dy}; score={score:.3f}, margin={margin:.3f}')
                    last_status=status
            except (requests.RequestException, TimeoutError, RuntimeError, StopIteration) as exc:
                status=f'NO VALID IMAGE: {exc}'
                if last_good is not None:
                    latest_display,_,_=overlay(last_good,None,chip,status)
                else:
                    latest_display=np.full((480,700,3),20,np.uint8)
                    cv2.putText(latest_display,status[:75],(12,60),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1)
                failures+=1
                print(status)
            else:
                last_good=frame.copy()
        if latest_display is not None:
            view,_=scaled_preview(latest_display,(1200,900))
            cv2.imshow(WINDOW,view)
        key=cv2.waitKey(40)&255
        if key in (ord('q'),27):break
        if key==ord('s') and latest_display is not None:
            filename=OUT/f'alignment_{datetime.now():%Y%m%d_%H%M%S}.png'
            cv2.imwrite(str(filename),latest_display)
            print('Saved',filename)
        if key==ord('c'):
            cv2.destroyAllWindows()
            calibrate(source)
            return monitor(source,tolerance_px,interval)
        try:
            if cv2.getWindowProperty(WINDOW,cv2.WND_PROP_VISIBLE)<1:break
        except cv2.error:break
    cv2.destroyAllWindows()



# -------------------------------- ROBOT INTERFACE -----------------------------
# These constants come from the ME470 TCP/robot program, not from image calibration.
ROBOT_NAME = 'meca_1'
ROBOT_IP = '192.168.0.100'
PIEZO_IP = '172.16.101.94'
PIEZO_PORT = 5000
TCP_TIMEOUT = 8.0
WORLD_FRAME = 'cell_world'
BASE_FRAME = f'robot:{ROBOT_NAME}:base'
BASE_TRANSFORM = (70, 190, -45, 0, 0, -90)
POSES = {
    'HOME': (70, 100, 200, -90, 90, 0),
    'P1': (95.5, 28, 155, -90, 90, 0),
    'P2': (95.5, 28, 143, -90, 90, 0),
    'P3': (-129, 28, 155, -90, 90, 0),
    'P4': (-129, 28, 148, -90, 90, 0),
}
SPEEDS = {'HOME': 20, 'P1': 20, 'P2': 5, 'P3': 15, 'P4': 2}
MAX_MANUAL_XY_STEP_MM = 0.05  # maximum per-axis operator-commanded step at P3
MAX_TOTAL_MANUAL_XY_MM = 0.10  # total absolute offset from P3, per-axis


def require_yes(message):
    if input(message + ' Type YES: ').strip().upper() != 'YES':
        raise RuntimeError('Sequence stopped by operator')


class PiezoTCP:
    """Keep the gripper TCP socket open; parse firmware ACK and completion lines."""
    def __init__(self):
        self.sock = None
        self.buffer = b''

    def __enter__(self):
        import socket
        self.sock = socket.create_connection((PIEZO_IP, PIEZO_PORT), timeout=TCP_TIMEOUT)
        self.sock.settimeout(TCP_TIMEOUT)
        greeting = self._line()
        if greeting != 'READY':
            self.sock.close()
            raise RuntimeError(f'Unexpected piezo greeting: {greeting!r}')
        print('Piezo TCP connected:', greeting)
        return self

    def __exit__(self, *_):
        if self.sock is not None:
            self.sock.close()

    def _line(self):
        while b'\n' not in self.buffer:
            block = self.sock.recv(1024)
            if not block:
                raise ConnectionError('Piezo controller disconnected')
            self.buffer += block
            if len(self.buffer) > 8192:
                raise RuntimeError('Excess piezo TCP response data')
        raw, self.buffer = self.buffer.split(b'\n', 1)
        return raw.decode('ascii', errors='replace').strip()

    def command(self, command):
        if command not in ('OPEN', 'CLOSE'):
            raise ValueError('Invalid piezo command')
        self.sock.sendall((command + '\n').encode('ascii'))
        ack = f'ACK:{command}'
        done = 'OPENED' if command == 'OPEN' else 'CLOSED'
        got_ack = False
        deadline = time.monotonic() + TCP_TIMEOUT
        while time.monotonic() < deadline:
            self.sock.settimeout(max(0.1, deadline - time.monotonic()))
            message = self._line()
            print(' ESP32:', message)
            if message.startswith(('ERROR', 'ERR:', 'FAULT:', 'NACK')):
                raise RuntimeError(message)
            if message == ack:
                got_ack = True
            if message == done:
                if not got_ack:
                    raise RuntimeError('Completion without command acknowledgement')
                return
        raise TimeoutError(f'Piezo did not report {done}')


def load_alignment():
    if not CAL.exists() or not TEMPLATE.exists():
        raise RuntimeError('Camera calibration missing. First run --calibrate.')
    data = json.loads(CAL.read_text())
    template = cv2.imread(str(TEMPLATE), cv2.IMREAD_GRAYSCALE)
    if template is None or tuple(template.shape[::-1]) != tuple(data['mount_roi'][2:]):
        raise RuntimeError('Saved template missing or wrong size. Recalibrate.')
    if data.get('camera_ip') != CAMERA_IP:
        raise RuntimeError('Camera IP differs from calibration. Recalibrate or verify camera identity.')
    return data, template


def measure_alignment_once(source='capture', tolerance_px=TOLERANCE_PX, samples=3):
    """Three independent fresh HTTP captures; fail closed on disagreement.

    Pixel slot-vs-chip error only. Slot width establishes local mm/px but is
    NOT a calibrated robot/world-frame translation. No automatic XY command.
    """
    cfg, template = load_alignment()
    x, y, w, h = cfg['mount_roi']
    chip = np.asarray(cfg['chip_reference_px'], float)
    anchor = np.asarray(cfg['slot_anchor_in_roi'], float)
    all_centers, all_scores, all_margins = [], [], []
    latest = None
    for k in range(samples):
        frame = acquire(source)
        if list(frame.shape) != list(cfg['frame_shape']):
            raise RuntimeError('Image resolution changed; recalibrate before interpreting pixels')
        origin, score, margin = template_match(
            frame, template, (x, y), SEARCH_RADIUS_PX,
            cfg.get('match_mode', 'edges'))
        if score < MIN_MATCH or margin < MIN_MATCH_MARGIN:
            raise RuntimeError(f'Slot unconfirmed (score={score:.3f}, margin={margin:.3f})')
        # Since sample series is at a stationary P3, reject large shifts.
        center = np.asarray(origin, float) + anchor
        all_centers.append(center)
        all_scores.append(score)
        all_margins.append(margin)
        latest = frame
    centers = np.asarray(all_centers)
    median = np.median(centers, axis=0)
    spread = float(max(np.linalg.norm(c - median) for c in centers))
    if spread > 5.0:
        raise RuntimeError(f'Camera location unstable: spread={spread:.2f} pixels')
    error = median - chip
    status = 'IMAGE ALIGNED' if np.max(np.abs(error)) <= tolerance_px else 'IMAGE MISALIGNED'
    mm = None
    if cfg.get('mm_per_px_at_slot') is not None:
        axis = np.asarray(cfg['width_axis_image_xy'], float)
        mm = float(np.dot(error, axis) * cfg['mm_per_px_at_slot'])
    display, _, _ = overlay(latest, median, chip, status,
                            min(all_scores), min(all_margins), mm)
    OUT.mkdir(exist_ok=True)
    path = OUT / f'P3_alignment_{datetime.now():%Y%m%d_%H%M%S}.png'
    cv2.imwrite(str(path), display)
    print('\n--- GREEN-SLOT CAMERA MEASUREMENT AT P3 ---')
    print('Status:', status)
    print(f'Slot: ({median[0]:.1f}, {median[1]:.1f}) px')
    print(f'Chip: ({chip[0]:.1f}, {chip[1]:.1f}) px')
    print(f'Slot - chip: x={error[0]:+.2f} px, y={error[1]:+.2f} px')
    if mm is not None:
        print(f'Approximate cross-slot image offset = {mm:+.4f} mm (slot plane only)')
    print(f'Match score={min(all_scores):.3f}, margin={min(all_margins):.3f}, spread={spread:.2f} px')
    print('Saved overlay:', path)
    print('No pixel-to-world XY Jacobian established. No robot correction inferred.')
    return {'status': status, 'error_x_px': float(error[0]),
            'error_y_px': float(error[1]), 'cross_slot_mm_est': mm,
            'score': float(min(all_scores)), 'spread_px': spread,
            'overlay_path': str(path)}


def robot_sequence(source='capture', execute=False, allow_manual_xy=False,
                   allow_manual_override=False, tolerance_px=TOLERANCE_PX):
    """Full robot + TCP sequence. No camera-derived automatic movements.

    Optional operator-entered small WORLD XY adjustment at P3 is propagated
    to the P4 descent and P3 retract. User provides motion values separately;
    they are NOT derived from pixel error or the measured slot width.
    """
    print('ME470 integrated sequence: HOME -> P1 -> OPEN -> P2 -> CLOSE')
    print(' -> P1 -> P3 -> GREEN-SLOT CAMERA CHECK -> P4 -> OPEN -> P3 -> CLOSE -> HOME')
    print('Robot:', ROBOT_IP, ' Piezo:', PIEZO_IP, ' Camera:', CAMERA_IP)
    print('P3:', POSES['P3'], 'P4:', POSES['P4'])
    print('NO automatic camera-based XY correction.')
    if not execute:
        print('PREVIEW ONLY. Re-run with --robot --execute to allow physical commands.')
        return

    require_yes('Verify robot path, insertion safety, current fixture geometry, and HV piezo wiring.')
    from robots_os import AssemblyCell
    from robots_os.adapters import Meca500
    from robots_os.core import Pose, Transform
    from robots_os.motion import Trajectory, Waypoint

    cell = AssemblyCell()
    cell.register_transform(Transform(WORLD_FRAME, BASE_FRAME, *BASE_TRANSFORM))
    robot = Meca500(
        name=ROBOT_NAME, host=ROBOT_IP, connect_timeout=5.0,
        activate_on_connect=True, home_on_connect=True,
        disconnect_on_exception=False, reset_error_on_connect=True,
    )
    cell.register_robot(robot)

    def move_pose(name, xyzrpy, speed):
        world = Pose(*xyzrpy, WORLD_FRAME)
        target = cell.transform_pose(world, BASE_FRAME)
        wp = Waypoint(f'to_{name}', target, 'pose', speed=speed, timeout=20.0)
        print(f'Robot -> {name}: {xyzrpy}')
        cell.execute_trajectory(Trajectory(f'move_{name}', (wp,), ROBOT_NAME))

    def with_xy(base, offset):
        p = list(base)
        p[0] += offset[0]
        p[1] += offset[1]
        return tuple(p)

    delta = (0.0, 0.0)
    at_p3 = False
    try:
        cell.connect_all()  # Connecting can home the arm: approved above.
        with PiezoTCP() as piezo:
            move_pose('HOME', POSES['HOME'], SPEEDS['HOME'])
            move_pose('P1', POSES['P1'], SPEEDS['P1'])
            # Do not pause *after* OPEN: firmware automatically CLOSES after ~10s.
            require_yes('At P1: safe to open and immediately descend to grasp at P2?')
            piezo.command('OPEN')
            try:
                move_pose('P2', POSES['P2'], SPEEDS['P2'])
            finally:
                piezo.command('CLOSE')
            require_yes('Verify chip securely held and lift/travel path to P3 is clear.')
            move_pose('P1_RETURN', POSES['P1'], SPEEDS['P1'])
            move_pose('P3', POSES['P3'], SPEEDS['P3'])
            at_p3 = True

            print('Capturing green-slot camera alignment at P3...')
            try:
                result = measure_alignment_once(source, tolerance_px)
            except (requests.RequestException, RuntimeError, TimeoutError, StopIteration,
                    ValueError, OSError, KeyError) as exc:
                result = None
                print('NO VALID CAMERA ALIGNMENT:', exc)

            if allow_manual_xy:
                print('Optional MANUAL world-frame XY adjustment at P3.')
                print('You must independently determine the direction and distance.')
                print('The slot-width mm/px scale is NOT a robot XY calibration.')
                raw = input('Enter world X,Y adjustment in mm (e.g. 0.02,-0.01), or ENTER to skip: ').strip()
                if raw:
                    parts = raw.split(',')
                    if len(parts) != 2:
                        raise ValueError('Expected two comma-separated mm values')
                    dx, dy = [float(v.strip()) for v in parts]
                    if not np.isfinite([dx, dy]).all():
                        raise ValueError('Nonfinite world XY adjustment')
                    if max(abs(dx), abs(dy)) > MAX_MANUAL_XY_STEP_MM:
                        raise RuntimeError('Manual correction exceeds 0.05 mm/axis limit')
                    if max(abs(dx), abs(dy)) > MAX_TOTAL_MANUAL_XY_MM:
                        raise RuntimeError('Manual offset exceeds global limit')
                    require_yes(f'Command world correction X={dx:+.4f} mm, Y={dy:+.4f} mm at P3? Confirm clearance.')
                    delta = (dx, dy)
                    move_pose('P3_OFFSET', with_xy(POSES['P3'], delta), 2)
                    print('Rechecking camera after operator-entered world XY correction...')
                    try:
                        result = measure_alignment_once(source, tolerance_px)
                    except (requests.RequestException, RuntimeError, TimeoutError,
                            StopIteration, ValueError, OSError, KeyError) as exc:
                        result = None
                        print('POST-CORRECTION CAMERA UNAVAILABLE:', exc)

            if result is None or result['status'] != 'IMAGE ALIGNED':
                print('STOP GATE: camera has NOT verified image alignment.')
                if not allow_manual_override:
                    raise RuntimeError('P4 descent prohibited; use independent visual verification and --allow-manual-override only if appropriate')
                require_yes('Camera alignment unconfirmed. Independently verify chip/slot position, all clearances, and safe P4 insertion. Override?')
            else:
                print('Image coordinates within tolerance, but Z/rotation/clearance are NOT verified.')

            target_p4 = with_xy(POSES['P4'], delta)
            target_p3 = with_xy(POSES['P3'], delta)
            require_yes(f'Confirm CURRENT P4 target {target_p4} is collision-free and safe to descend?')
            move_pose('P4', target_p4, SPEEDS['P4'])
            at_p3 = False
            require_yes('At P4: safe to OPEN and immediately retract to the adjusted P3?')
            piezo.command('OPEN')
            try:
                move_pose('P3_RETRACT', target_p3, 5)
                at_p3 = True
            finally:
                piezo.command('CLOSE')
            require_yes('Confirm clear path from current P3 to HOME?')
            move_pose('HOME_END', POSES['HOME'], SPEEDS['HOME'])
            print('Sequence completed.')
    finally:
        print('Closing robot session. If sequence aborted, verify actual robot pose before retrying.')
        cell.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--calibrate', action='store_true', help='Manual image reference calibration; no robot commands')
    mode.add_argument('--monitor', action='store_true', help='Display live green-slot crosshair alignment; no robot commands')
    mode.add_argument('--measure', action='store_true', help='Take 3 independent camera measurements at P3; no robot commands')
    mode.add_argument('--robot', action='store_true', help='Full robot+piezo sequence (preview unless --execute)')
    parser.add_argument('--source', choices=('capture', 'stream'), default='capture')
    parser.add_argument('--interval', type=float, default=CAPTURE_INTERVAL_S)
    parser.add_argument('--tolerance-px', type=float, default=TOLERANCE_PX)
    parser.add_argument('--execute', action='store_true', help='Allow approved physical robot/piezo sequence')
    parser.add_argument('--manual-xy', action='store_true', help='At P3, permit explicitly entered WORLD XY correction, with limits')
    parser.add_argument('--allow-manual-override', action='store_true', help='Require operator override if image alignment invalid before P4')
    args = parser.parse_args()
    if args.calibrate:
        calibrate(args.source)
    elif args.monitor:
        monitor(args.source, args.tolerance_px, max(0.5, args.interval))
    elif args.measure:
        print(json.dumps(measure_alignment_once(args.source, args.tolerance_px), indent=2))
    else:
        robot_sequence(args.source, args.execute, args.manual_xy,
                       args.allow_manual_override, args.tolerance_px)


if __name__ == '__main__':
    main()
