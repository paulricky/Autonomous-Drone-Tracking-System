#!/usr/bin/env python3
"""Measure the Mac landmark reference relative to the commissioned drone map axes."""
import argparse
from pathlib import Path
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/robotics_tools'))
from robotics_tools.hand_tracking.tracker import LatestFrameCamera, MediaPipeHandTracker
from robotics_tools.hand_tracking.calibration import PointingReferenceCapture


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frame-id', required=True, help='same reference identifier commissioned on the Pi')
    parser.add_argument('--output', default='calibration_data/hand/pointing_reference.json')
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--reference-error-deg', type=float, required=True,
                        help='measured uncertainty aligning the physical map axes')
    parser.add_argument('--valid-minutes', type=float, default=30)
    parser.add_argument('--samples', type=int, default=30)
    args=parser.parse_args()
    if not 0 < args.reference_error_deg < 15 or not 1 <= args.valid_minutes <= 120 or not 20 <= args.samples <= 300:
        parser.error('positive measured alignment uncertainty, 1-120 minute validity, and 20-300 samples required')
    import cv2
    camera=LatestFrameCamera(args.camera)
    tracker=MediaPipeHandTracker()
    reference=PointingReferenceCapture(args.samples)
    previous_capture=0
    try:
        while True:
            image,captured=camera.latest()
            if image is None or captured <= previous_capture:
                time.sleep(.01)
                continue
            previous_capture=captured
            hand=tracker.process(image,captured)
            status=reference.observe(hand,image.shape)
            overlay=tracker.draw(image,hand,status['message'])
            cv2.putText(overlay,'Point along measured map +X/+Y/+Z, press 1/2/3; W save; Q quit',(10,125),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,255,255),1)
            cv2.putText(overlay,'Counts +X/+Y/+Z: '+str(status['counts']),(10,150),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,255),1)
            cv2.imshow('Pointing reference calibration',overlay)
            key=cv2.waitKey(10)&255
            if key in (ord('1'),ord('2'),ord('3')):
                reference.begin_axis(key-ord('1'))
            if key==ord('q'):
                break
            if key==ord('w'):
                try:
                    reference.save(args.output,args.frame_id,args.reference_error_deg,
                                   args.valid_minutes,args.samples)
                except ValueError as error:
                    print(str(error),flush=True)
                    continue
                print('Saved',args.output)
                break
    finally:
        tracker.close();camera.close();cv2.destroyAllWindows()


if __name__=='__main__':
    main()
