import os
import cv2
from ultralytics import YOLO
from google import genai

# Load YOLOv8 model (place weights locally; ignored by .gitignore)
MODEL_PATH = os.getenv("YOLO_WEIGHTS", "best.pt")
GEMINI_API_KEY = os.getenv("GEMINI_API_KEY", "")

model = YOLO(MODEL_PATH)
client = genai.Client(api_key=GEMINI_API_KEY) if GEMINI_API_KEY else None


def assess_severity_with_llm(detections: list[dict]) -> str:
    if not detections:
        return "No structural defects detected."
    if client is None:
        return f"Detected {len(detections)} defect(s). Set GEMINI_API_KEY for automated severity report."

    prompt = (
        "You are a railway structural health monitoring assistant. "
        "Given these YOLOv8 rail-track detection results (class, confidence, bounding box), "
        "classify overall severity (Low / Moderate / Critical) and recommend immediate maintenance action:\n"
        f"{detections}"
    )
    response = client.models.generate_content(
        model="gemini-2.5-flash",
        contents=prompt,
    )
    return response.text


def analyze_frame(image_path: str, output_path: str = "annotated_output.jpg") -> None:
    results = model.predict(source=image_path, conf=0.40, save=False)
    detections = []

    for r in results:
        annotated = r.plot()
        cv2.imwrite(output_path, annotated)
        for box in r.boxes:
            cls_id = int(box.cls[0])
            detections.append({
                "defect_type": model.names[cls_id],
                "confidence": round(float(box.conf[0]), 3),
                "bbox_xyxy": [round(float(x), 1) for x in box.xyxy[0].tolist()],
            })

    report = assess_severity_with_llm(detections)
    print("=== Detection Summary ===")
    print(detections)
    print("\n=== Diagnostic Assessment ===")
    print(report)


if __name__ == "__main__":
    sample_img = "sample_track.jpg"
    if os.path.exists(sample_img):
        analyze_frame(sample_img)
    else:
        print(f"Place a track image at '{sample_img}' and run again.")