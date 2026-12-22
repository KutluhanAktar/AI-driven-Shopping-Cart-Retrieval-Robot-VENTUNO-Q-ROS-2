import os
from threading import Lock, Thread
from time import sleep

import cv2
import numpy as np
import gi

gi.require_version("Gst", "1.0")
from gi.repository import Gst


class CartDataCollection:
    def __init__(self, camera_index=0, width=640, height=480, fps=30):
        self.camera_index = camera_index
        self.width = width
        self.height = height
        self.fps = fps

        self.cart_params = {
            "lift_distance": ["0cm", "15cm", "20cm", "25cm"],
            "state": ["empty", "full"],
        }

        self.frame_lock = Lock()
        self.latest_frame = None
        self.running = True

        Gst.init(None)
        pipeline_str = (
            f"qtiqmmfsrc camera={self.camera_index} name=camsrc video_0::type=preview ! "
            f"image/jpeg,width={self.width},height={self.height},framerate={self.fps}/1 ! "
            f"multiqueue ! appsink name=sink emit-signals=false max-buffers=2 drop=true sync=false"
        )
        self.pipeline = Gst.parse_launch(pipeline_str)
        self.appsink = self.pipeline.get_by_name("sink")
        if self.appsink is None:
            raise RuntimeError("Could not find 'sink' element in GStreamer pipeline")

        ret = self.pipeline.set_state(Gst.State.PLAYING)
        if ret == Gst.StateChangeReturn.FAILURE:
            raise RuntimeError(
                f"Failed to start MIPI-CSI GStreamer pipeline on camera={self.camera_index}"
            )

        sleep(2)

    def _read_frame(self):
        timeout_ns = int(0.5 * Gst.SECOND)
        sample = self.appsink.emit("try-pull-sample", timeout_ns)
        if sample is None:
            return None

        buf = sample.get_buffer()
        ok, map_info = buf.map(Gst.MapFlags.READ)
        if not ok:
            return None
        try:
            raw_bytes = np.frombuffer(map_info.data, dtype=np.uint8)
            return cv2.imdecode(raw_bytes, cv2.IMREAD_COLOR)
        finally:
            buf.unmap(map_info)

    def display_camera_feed(self):
        frame = self._read_frame()
        if frame is not None:
            with self.frame_lock:
                self.latest_frame = frame
            cv2.imshow("Camera Preview", frame)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            self.stop()

    def camera_feed(self):
        while self.running:
            self.display_camera_feed()

    def save_cart_img_samples(self, key_params):
        try:
            state_idx = int(key_params[0].strip())
            lift_idx = int(key_params[1].strip())
            batch = int(key_params[2].strip())

            state_name = self.cart_params["state"][state_idx]
            lift_name = self.cart_params["lift_distance"][lift_idx]
        except (ValueError, IndexError):
            print("Invalid parameter values or out-of-range indices.")
            return

        if batch <= 0:
            print("Batch size must be greater than 0.")
            return

        out_dir = state_name
        os.makedirs(out_dir, exist_ok=True)
        base_prefix = os.path.join(out_dir, f"{state_name}_{lift_name}")

        for sample_num in range(1, batch + 1):
            with self.frame_lock:
                frame_to_save = None if self.latest_frame is None else self.latest_frame.copy()

            if frame_to_save is None:
                print("No camera frame available yet; skipping sample.")
            else:
                img_path = f"{base_prefix}_{sample_num}.jpg"
                cv2.imwrite(img_path, frame_to_save)
                print("Shopping Cart Image Sample Saved: " + img_path)

            sleep(0.5)

    def obtain_and_decode_input(self):
        while self.running:
            try:
                passed_params = input("Please enter the current cart parameters (state,lift,batch): ")
            except (EOFError, KeyboardInterrupt):
                self.stop()
                break

            decoded_params = passed_params.split(",")
            if len(decoded_params) == 3:
                self.save_cart_img_samples(decoded_params)
            else:
                print("Wrong parameters! Expected 3 comma-separated values: state_idx,lift_idx,batch")

    def stop(self):
        if not self.running:
            return
        self.running = False
        if self.pipeline is not None:
            self.pipeline.set_state(Gst.State.NULL)
        cv2.destroyAllWindows()
        print("\nCamera Feed Stopped!")


if __name__ == "__main__":
    collector = CartDataCollection(camera_index=0, width=640, height=480, fps=30)
    Thread(target=collector.camera_feed, daemon=True).start()
    collector.obtain_and_decode_input()
