import argparse
import io
import time
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description="L1 EDU RGB terrain segmentation")
    parser.add_argument("--topic", default="/rs_rgb_img/compressed")
    parser.add_argument("--mask-topic", default="/terrain_camera/mask")
    parser.add_argument("--weights", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--threshold", type=float, default=0.60)
    parser.add_argument("--size", type=int, help="Square model input size in pixels")
    parser.add_argument("--duration", type=float, help="Exit after this many seconds of live capture")
    args = parser.parse_args()
    if not 0 < args.threshold <= 1:
        parser.error("--threshold must be in (0, 1]")
    if args.size is not None and (args.size < 128 or args.size % 32):
        parser.error("--size must be a multiple of 32 and at least 128")
    if args.duration is not None and args.duration <= 0:
        parser.error("--duration must be positive")
    import numpy as np
    import torch
    from PIL import Image
    from torch.nn import functional as F

    from transformers import SegformerForSemanticSegmentation, SegformerImageProcessor

    device = torch.device(args.device)
    processor = SegformerImageProcessor.from_pretrained(args.weights, local_files_only=True)
    if args.size:
        processor.size = {"height": args.size, "width": args.size}
    model = SegformerForSemanticSegmentation.from_pretrained(
        args.weights, local_files_only=True, use_safetensors=True,
    ).to(device).eval()
    names = model.config.label2id
    if not {"void", "grass", "gravel"}.issubset(names):
        parser.error("Model must define void, grass, and gravel")

    # Use the same blend and truncation as the original overlay, once per byte.
    blend = np.empty((4, 256, 3), dtype=np.uint8)
    values = np.arange(256, dtype=np.uint8)[:, None]
    blend[:] = values
    for label, color in ((1, [38, 190, 75]), (2, [255, 145, 25])):
        blend[label] = (0.55 * values + 0.45 * np.array(color)).astype(np.uint8)
    channels = np.arange(3)

    def infer(image):
        inputs = processor(images=image, return_tensors="pt").to(device)
        with torch.inference_mode(), torch.autocast(device_type=device.type, enabled=device.type == "cuda"):
            logits = model(**inputs).logits.float()
            logits = F.interpolate(logits, size=inputs.pixel_values.shape[-2:], mode="bilinear",
                                   align_corners=False)
            confidence, labels = logits.softmax(dim=1).max(dim=1)
            labels = labels[0]
            valid = (confidence[0] >= args.threshold) & (labels != names["void"])
            mask = torch.full_like(labels, 3, dtype=torch.uint8)
            mask.masked_fill_(labels == names["grass"], 1)
            mask.masked_fill_(labels == names["gravel"], 2)
            mask.masked_fill_(~valid, 0)
            mask_image = Image.fromarray(mask.cpu().numpy())

        full_mask = np.asarray(mask_image.resize(image.size, Image.Resampling.NEAREST))
        original_size = image.size
        image.thumbnail((960, 720), Image.Resampling.BILINEAR)
        preview_mask = (full_mask if image.size == original_size else
                        np.asarray(mask_image.resize(image.size, Image.Resampling.NEAREST)))
        rgb = np.asarray(image)
        colored = (preview_mask == 1) | (preview_mask == 2)
        if np.count_nonzero(colored) < preview_mask.size // 4:
            overlay = rgb.copy()
            overlay[colored] = blend[preview_mask[colored, None], rgb[colored], channels]
        else:
            overlay = blend[preview_mask[..., None], rgb, channels]

        return full_mask, overlay

    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage, Image as RosImage

    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("l1_terrain_segmentation")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    mask_pub = node.create_publisher(RosImage, args.mask_topic, qos)
    overlay_pub = node.create_publisher(CompressedImage, "/terrain_camera/overlay/compressed", qos)
    frames = 0
    elapsed = 0.0

    def process(message):
        nonlocal frames, elapsed
        started = time.monotonic()
        with Image.open(io.BytesIO(bytes(message.data))) as source:
            image = source.convert("RGB")
        mask, overlay = infer(image)
        result = RosImage()
        result.header = message.header
        result.height, result.width = mask.shape
        result.encoding = "mono8"
        result.step = result.width
        result.data = mask.tobytes()
        mask_pub.publish(result)

        buffer = io.BytesIO()
        Image.fromarray(overlay).save(buffer, format="JPEG", quality=85)
        preview = CompressedImage()
        preview.header = message.header
        preview.format = "jpeg"
        preview.data = buffer.getvalue()
        overlay_pub.publish(preview)
        temporary = args.output / ".overlay.jpg"
        temporary.write_bytes(bytes(preview.data))
        temporary.replace(args.output / "overlay.jpg")
        frames += 1
        elapsed += time.monotonic() - started
        if frames == 1:
            node.get_logger().info(f"First mask {result.width}x{result.height}, frame {result.header.frame_id}")

    subscription = node.create_subscription(CompressedImage, args.topic, process, qos)
    node.get_logger().info(f"Subscribing to {subscription.topic_name}")
    try:
        deadline = float("inf") if args.duration is None else time.monotonic() + args.duration
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        if frames:
            node.get_logger().info(f"Published {frames} masks, mean processing {elapsed / frames * 1000:.0f} ms/frame")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if not frames:
        raise SystemExit("No camera frames received")


if __name__ == "__main__":
    main()


