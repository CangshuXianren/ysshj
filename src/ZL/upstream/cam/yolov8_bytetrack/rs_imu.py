import pyrealsense2 as rs
import math
import time

def check_device():
    ctx = rs.context()
    devices = ctx.query_devices()
    if len(devices) == 0:
        print("No device connected!")
        return False
    return True

if __name__ == "__main__":
    if not check_device():
        exit(1)

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.accel, rs.format.any)
    config.enable_stream(rs.stream.gyro, rs.format.any)

    try:
        pipeline.start(config)
    except Exception as e:
        print(f"Error starting pipeline: {e}")
        exit(1)

    align_to = rs.stream.accel
    align = rs.align(align_to)
    while True:
        frames = pipeline.wait_for_frames()
        aligned_frames = align.process(frames)

        accel = aligned_frames[0].as_motion_frame().get_motion_data()

        pitch_xy = math.sqrt(accel.x * accel.x + accel.y * accel.y)

        pitch = math.atan2(-accel.z, pitch_xy) * 57.3    

        roll_zy = math.sqrt(accel.z * accel.z + accel.y * accel.y)
        roll = math.atan2(-accel.x, roll_zy) * 57.3
        print("roll:%.3f, pitch:%.3f" % (roll, pitch))
        time.sleep(1)