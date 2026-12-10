import cv2
from ultralytics import YOLO
from huggingface_hub import hf_hub_download

# Objects that the detector is allowed to return
OBJECTS_DETECTION_LIST = [
    "cell phone",
    "laptop",
    "tv",
    "backpack"
]


class ObjectDetectorWrapper:

    def __init__(
        self,
        # Use "yolo11n.pt" (or "yolo11s.pt") for 80 standard COCO classes.
        # Use "yolov8s-worldv2.pt" if you want to detect ANY custom object name.
        # model_path="yolo11n.pt",
        model_path = hf_hub_download(repo_id="abhishekdey/bottle-yolo26-seg", filename="best.pt"),
        score_threshold=0.10
    ):
        self.score_threshold = score_threshold
        self.model = YOLO(model_path)

        # OPTIONAL: If using "yolov8s-worldv2.pt", uncomment the line below to restrict
        # detection strictly to your custom list (works with ANY everyday object name!):
        # self.model.set_classes(OBJECTS_DETECTION_LIST)

        print("Object detector initialized.")

    def run_detection(self, frame) -> tuple:
        """
        Takes an OpenCV BGR image.
        Detects objects using YOLO.
        Filters unwanted objects.
        Draws bounding boxes.
        Returns the highest-confidence matching object and annotated frame.
        """
        if frame is None or frame.size == 0:
            print("Received empty frame.")
            return "None", frame

        # Mirror webcam image
        # frame = cv2.flip(frame, 1)

        # Get image dimensions
        height, width = frame.shape[:2]

        # Note: Kept your original RGB conversion so your downstream display matches
        # what you had before. (If your colors look inverted later, change this to frame.copy())
        annotated_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        

        # Run inference directly on the BGR frame (no mp.Image or timestamps needed)
        results = self.model(
            frame,
            conf=self.score_threshold,
            max_det=10,
            verbose=False
        )

        # No detections
        if not results or len(results[0].boxes) == 0:
            return "None", annotated_frame

        # Store matching detections
        detected_objects = []

        # Process each detection
        for box in results[0].boxes:
            cls_id = int(box.cls[0])
            category_name = self.model.names[cls_id].lower()

            # Ignore objects outside our allowed list (uncomment if needed)
            # if category_name not in OBJECTS_DETECTION_LIST:
            #     continue

            confidence = float(box.conf[0])

            # YOLO provides [x1, y1, x2, y2] directly
            x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())

            # Clamp coordinates to image boundaries
            x1 = max(0, min(width - 1, x1))
            y1 = max(0, min(height - 1, y1))
            x2 = max(0, min(width - 1, x2))
            y2 = max(0, min(height - 1, y2))

            # Ignore invalid boxes
            if x2 <= x1 or y2 <= y1:
                continue

            detected_objects.append(
                (category_name, confidence, x1, y1, x2, y2)
            )

        # No matching objects found
        if not detected_objects:
            return "None", annotated_frame

        # Sort by confidence (highest first)
        detected_objects.sort(
            key=lambda detection: detection[1],
            reverse=True
        )

        # Draw all matching detections
        for detection in detected_objects:
            name, confidence, x1, y1, x2, y2 = detection

            # Bounding box
            cv2.rectangle(
                annotated_frame,
                (x1, y1),
                (x2, y2),
                (0, 255, 0),
                2
            )

            # Label
            label = f"{name}: {confidence:.2f}"

            (text_w, text_h), baseline = cv2.getTextSize(
                label,
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                2
            )

            label_y = max(y1, text_h + 10)

            # Label background
            cv2.rectangle(
                annotated_frame,
                (x1, label_y - text_h - 10),
                (x1 + text_w, label_y + baseline - 5),
                (0, 255, 0),
                -1
            )

            # Label text
            cv2.putText(
                annotated_frame,
                label,
                (x1, label_y - 5),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 0, 0),
                2,
                cv2.LINE_AA
            )

        # Return highest-confidence matching detection
        best_detection = detected_objects[0]
        detected_name = best_detection[0]
        detected_confidence = best_detection[1]

        print(
            f"Object detected: {detected_name} "
            f"({detected_confidence:.2f})"
        )

        return detected_name, annotated_frame

    def close(self):
        # Kept for compatibility with your existing cleanup code
        pass
