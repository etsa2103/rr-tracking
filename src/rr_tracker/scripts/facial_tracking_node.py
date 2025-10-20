#!/usr/bin/env python3

import rospy
import numpy as np
import cv2
import mediapipe as mp
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String, Float32, UInt16
from rr_tracker.msg import TrackingState, BoundingBox
from geometry_msgs.msg import Point

# === Main Tracker Class ===
class FacialTrackingNode:
    def __init__(self):
        # ROS and Model Setup
        rospy.init_node("facial_tracking_node")
        self.bridge = CvBridge()
        self.blaze_pose = mp.solutions.pose.Pose(
            static_image_mode=False, 
            model_complexity=1, 
            min_detection_confidence=0.5)
        self.draw_utils = mp.solutions.drawing_utils
        self.drawing_spec = self.draw_utils.DrawingSpec(thickness=1, circle_radius=1)
        
        # Settings
        self.use_clahe = True
        self.night_mode = rospy.get_param("/night_mode", True)
        rospy.loginfo(f"[rr_tracker/facial_tracking] Night mode is set to {self.night_mode}")

        # ROS Publishers/Subscribers
        if(self.night_mode):
            rospy.Subscriber("/boson/image_raw", Image, self.image_cb)
            self.encoding = "mono16"
        else:
            rospy.Subscriber("/boson/image_raw", Image, self.image_cb)
            self.encoding = "mono16"
        self.tracking_state_pub = rospy.Publisher("/facial_tracking/trackingState", TrackingState, queue_size=10)
        
        # Bounding boxes
        self.last_body_box = None
        self.last_body_box_time = None
        self.last_nostril_box = None
        self.last_nostril_box_time = None
    
    # ================================================================================================================================      
    # ====================================================== Callback Functions ======================================================
    # ================================================================================================================================
    
    # ==== Image Callback =====
    def image_cb(self, msg):
        try:
            # ========= Add images to state message =========
            tracking_state_msg = TrackingState()
            tracking_state_msg.image_annotated = self.bridge.cv2_to_imgmsg(np.zeros((640, 512, 3), dtype=np.uint8), encoding="rgb8")
            tracking_state_msg.image_nostrils = self.bridge.cv2_to_imgmsg(np.zeros((640, 512), dtype=np.uint16), encoding="mono16")
            
            # ========= Process the incoming image =========
            image_raw = self.bridge.imgmsg_to_cv2(msg, desired_encoding=self.encoding)
            image_temp = np.clip((image_raw * 0.009 - 238), -30, 140)
            h, w = image_raw.shape
            now = rospy.get_time()
            norm = ((image_raw - np.min(image_raw)) / (np.ptp(image_raw) + 1e-5) * 255).astype(np.uint8)
            if(self.use_clahe):
                clahe = cv2.createCLAHE(clipLimit=4.0, tileGridSize=(16, 16))
                clahe_applied = clahe.apply(norm)
                image_rgb = cv2.cvtColor(clahe_applied, cv2.COLOR_GRAY2RGB)
            else:
                image_rgb = cv2.cvtColor(norm, cv2.COLOR_GRAY2RGB)
            
            # ========= Pose Detection =========
            pose_result = self.blaze_pose.process(image_rgb)
            if not pose_result.pose_landmarks:
                rospy.logdebug(f"[rr_tracker/facial_tracking] No pose detected by BlazePose")
                self.tracking_state_pub.publish(tracking_state_msg)
                return
            landmarks = pose_result.pose_landmarks.landmark
            # Update subject motion and landmark messages
            tracking_state_msg.subject_motion = Float32(data=self.get_motion_value(landmarks, now))
            for lm in landmarks:
                pt = Point()
                pt.x, pt.y, pt.z = int(lm.x*w), int(lm.y*h), 0.0
                tracking_state_msg.landmarks.append(pt)
            # Update pose type message
            pose_type = self.determine_face_pose(landmarks)
            tracking_state_msg.pose_type = String(data = pose_type)

            # ========= Add boxes to image =========
            annotated_image = image_rgb.copy()
            self.draw_utils.draw_landmarks(annotated_image, pose_result.pose_landmarks, mp.solutions.pose.POSE_CONNECTIONS)
            nostril_box = self.get_nostril_box(landmarks, pose_type, w, h)
            body_box = self.get_body_box(landmarks, w, h)
            # Annotate and publish nostril box (as cropped image)
            if self.last_nostril_box:
                x_min, y_min, x_max, y_max = self.last_nostril_box
                if x_max > x_min and y_max > y_min:
                    cv2.rectangle(annotated_image, (x_min, y_min), (x_max, y_max), (255, 0, 0), 1)
                    image_nostril_msg = self.bridge.cv2_to_imgmsg(image_raw[y_min:y_max, x_min:x_max], encoding='mono16')
                    image_nostril_msg.header = msg.header
                    tracking_state_msg.image_nostrils = image_nostril_msg
            # Annotate and publish body box (as bounding box)
            x_min, y_min, x_max, y_max = body_box if body_box else (0, 0, w, h)
            cv2.rectangle(annotated_image, (x_min, y_min), (x_max, y_max), (0, 0, 255), 1)
            body_box_msg = BoundingBox()
            body_box_msg.xmin = UInt16(data=x_min)
            body_box_msg.ymin = UInt16(data=y_min)
            body_box_msg.xmax = UInt16(data=x_max)
            body_box_msg.ymax = UInt16(data=y_max)
            tracking_state_msg.body_box = body_box_msg
                
            # ========= Publish annotated image =========
            annotated_msg = self.bridge.cv2_to_imgmsg(annotated_image, encoding='rgb8')
            annotated_msg.header = msg.header
            tracking_state_msg.image_annotated = annotated_msg
            
            # ========= Stability Check =========
            tracking_state_msg.tracking_stable = self.estimate_stability(nostril_box, now)
            
            # ========= Update State =========
            self.tracking_state_pub.publish(tracking_state_msg)

        except Exception as e:
            rospy.logerr(f"[rr_tracker/facial_tracking] Error: {e}")
      
    # ================================================================================================================================      
    # ======================================================= Helper Functions =======================================================
    # ================================================================================================================================
    
    # ========= Stability Estimation =========
    def estimate_stability(self, new_box, now):
        if new_box is not None:
            if self.last_nostril_box is None or self.last_nostril_box_time is None:
                stable = True
            else:
                cx1, cy1 = (self.last_nostril_box[0] + self.last_nostril_box[2]) / 2, (self.last_nostril_box[1] + self.last_nostril_box[3]) / 2
                cx2, cy2 = (new_box[0] + new_box[2]) / 2, (new_box[1] + new_box[3]) / 2
                speed = np.linalg.norm([cx2 - cx1, cy2 - cy1]) / (now - self.last_nostril_box_time + 1e-5)
                stable = (speed < 300)
            self.last_nostril_box = smooth_box(self.last_nostril_box, new_box)
            self.last_nostril_box_time = now
            return Bool(data=stable)
        else:
            return Bool(data=False)
                
    # ====== Pose Type Classification ======
    def determine_face_pose(self, landmarks):
        lm = mp.solutions.pose.PoseLandmark
        try:
            nose, left_eye, right_eye = landmarks[lm.NOSE], landmarks[lm.LEFT_EYE], landmarks[lm.RIGHT_EYE]
        except IndexError:
            return 'unknown'
        if not all(valid_landmark(l) for l in [nose, left_eye, right_eye]):
            return 'unknown'

        nose_pt, left_pt, right_pt = np.array([nose.x, nose.y]), np.array([left_eye.x, left_eye.y]), np.array([right_eye.x, right_eye.y])
        eye_vec = right_pt - left_pt
        if np.linalg.norm(eye_vec) < 1e-5:
            return 'unknown'
        else:
            eye_dir = eye_vec / np.linalg.norm(eye_vec)
            proj = np.dot(nose_pt - left_pt, eye_dir)
            rel_pos = proj / np.linalg.norm(eye_vec)
            return 'frontal' if 0.25 <= rel_pos <= 0.75 else 'right' if rel_pos < 0.25 else 'left'

    # ===============================================
    def get_nostril_box(self, landmarks, pose, w, h):
        lm = mp.solutions.pose.PoseLandmark
        if pose in ['left', 'right']:
            if pose == 'left':
                eye, mouth, ear, direction = landmarks[lm.LEFT_EYE], landmarks[lm.MOUTH_LEFT], landmarks[lm.LEFT_EAR], -1
            elif pose == 'right':
                eye, mouth, ear, direction = landmarks[lm.RIGHT_EYE], landmarks[lm.MOUTH_RIGHT], landmarks[lm.RIGHT_EAR], 1
            if not (valid_landmark(eye) and valid_landmark(mouth)):
                rospy.logdebug(f"[rr_tracker/facial_tracking] BlazePose does not have sufficient landmarks for nose tracking")
                return None
            # Convert to image coordinates
            eye_pt = np.array([eye.x * w, eye.y * h])
            mouth_pt = np.array([mouth.x * w, mouth.y * h])
            mid_pt = (eye_pt + mouth_pt) / 2
            # find point 40 percent of the way from mouth to eye
            mid_pt = (mid_pt + mouth_pt * 0.4) / 1.4
            # Vector from mouth to eye
            vec = eye_pt - mouth_pt
            norm_vec = vec / (np.linalg.norm(vec) + 1e-6)
            # Rotate 90° to get perpendicular direction (CCW), flip for left view
            perp_vec = direction * np.array([-norm_vec[1], norm_vec[0]]) * 1.1
            # Use ear distance to set scale
            if valid_landmark(ear):
                ear_pt = np.array([ear.x * w, ear.y * h])
                ear_dist = np.linalg.norm(ear_pt - mouth_pt)
            else:
                ear_dist = np.linalg.norm(vec)
            # Estimate nose position
            offset_dist = 0.3 * ear_dist
            nose_pt = mid_pt + perp_vec * offset_dist
            # Define box around nose
            box_w = int(ear_dist * 0.5)
            box_h = int(ear_dist * 0.5)
            x_min = max(int(nose_pt[0] - box_w // 2), 0)
            y_min = max(int(nose_pt[1] - box_h // 2), 0)
            x_max = min(int(nose_pt[0] + box_w // 2), w)
            y_max = min(int(nose_pt[1] + box_h // 2), h)
        elif pose == 'frontal':
            try:
                nose, mouth = landmarks[lm.NOSE], landmarks[lm.MOUTH_LEFT] 
                left_face, right_face = landmarks[lm.LEFT_EAR], landmarks[lm.RIGHT_EAR]
                if not all(valid_landmark(l) for l in [nose, left_face, right_face, mouth]):
                    rospy.logdebug(f"[rr_tracker/facial_tracking] Error getting landmarks from frontal view")
                    return None
            except IndexError:
                rospy.logdebug(f"[rr_tracker/facial_tracking] Missing key BlazePose landmarks for frontal box.")
                return None
            # Define box around nose
            box_w = int(abs(right_face.x - left_face.x) * w * 0.4)
            box_h = int(abs(mouth.y - nose.y) * h * 0.7) 
            x_min = max(int((nose.x*w) - box_w // 2), 0)
            y_min = max(int((nose.y*h) - box_h // 4), 0)
            x_max = min(int((nose.x*w) + box_w // 2), w)
            y_max = min(int((nose.y*h)  + box_h * 3 // 4), h)

        return (x_min, y_min, x_max, y_max)
    
    def get_body_box(self, landmarks, w, h):
        xs = [lm.x for lm in landmarks if valid_landmark(lm)]
        ys = [lm.y for lm in landmarks if valid_landmark(lm)]
        if not xs or not ys:
            return None
        else:
            x_padding = (max(xs)-min(xs)) * 0.40
            y_padding = (max(ys)-min(ys)) * 0.25
            x_min = max(0,int((min(xs)-x_padding) * w))
            y_min = max(0,int((min(ys)-y_padding) * h))
            x_max = min(w,int((max(xs)+x_padding) * w))
            y_max = min(h,int((max(ys)+y_padding) * h))
            return (x_min, y_min, x_max, y_max)
    
    def get_motion_value(self, pose_landmarks, timestamp):
        if not hasattr(self, 'last_landmarks'):
            self.last_landmarks = None
            self.last_motion_check_time = None

        # Extract normalized coordinates (x, y) for all landmarks with sufficient visibility
        coords = []
        for lm in pose_landmarks:
            if valid_landmark(lm):
                coords.append([lm.x, lm.y])
            else:
                coords.append(None)

        # Initialize or check movement
        if self.last_landmarks is None:
            self.last_landmarks = coords
            self.last_motion_check_time = timestamp
            return 0  # Can't detect movement on first frame

        # Compute displacement for each visible landmark
        total_motion = 0
        valid_points = 0
        for i in range(len(coords)):
            if coords[i] is not None and self.last_landmarks[i] is not None:
                dist = np.linalg.norm(np.array(coords[i]) - np.array(self.last_landmarks[i]))
                total_motion += dist
                valid_points += 1

        self.last_landmarks = coords
        self.last_motion_check_time = timestamp

        if valid_points == 0:
            return 0  # No valid points to compare

        avg_motion = total_motion / valid_points

        return avg_motion
    
# =========================================================================================================
# =========================================== Utility Functions ===========================================
# =========================================================================================================
def valid_landmark(lm, threshold=0.5):
    if hasattr(lm, 'visibility'):
        return lm.visibility > threshold
    elif hasattr(lm, 'presence'):
        return lm.presence > threshold
    else:
        return False

def smooth_box(prev_box, new_box, alpha=0.3):
    if prev_box is None:
        return new_box
    return tuple([int(prev_box[i] * (1 - alpha) + new_box[i] * alpha) for i in range(4)])

# ========= Main =========
if __name__ == "__main__":
    try:
        FacialTrackingNode()
    except Exception as e:
        rospy.logerr(f"[rr_tracker/facial_tracking(test)] Error initializing node: {e}")
    rospy.spin()
