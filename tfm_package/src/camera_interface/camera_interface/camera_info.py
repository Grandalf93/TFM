import pyrealsense2 as rs

def detect_imu_chip():
    ctx = rs.context()
    devices = ctx.query_devices()
    
    if len(devices) == 0:
        print("No RealSense devices found!")
        return
        
    for device in devices:
        print(f"Device Name: {device.get_info(rs.camera_info.name)}")
        print(f"Serial Number: {device.get_info(rs.camera_info.serial_number)}")
        
        sensors = device.query_sensors()
        for sensor in sensors:
            # Locate the Motion Module
            if sensor.supports(rs.camera_info.name) and "motion" in sensor.get_info(rs.camera_info.name):
                accel_rates = set()
                
                # Retrieve and group all available FPS rates for the accelerometer
                for profile in sensor.get_stream_profiles():
                    if profile.stream_type() == rs.stream.accel:
                        accel_rates.add(profile.fps())
                
                print(f"Supported Accel Rates (FPS): {sorted(list(accel_rates))}")
                
                # Check for rate-fingerprint
                if 63 in accel_rates:
                    print("--> IMU Chip: Bosch BMI055 (Legacy variant)")
                elif 100 in accel_rates:
                    print("--> IMU Chip: Bosch BMI085 / BMI088 (Modern variant)")
                else:
                    print("--> IMU Chip: Unknown Motion Sensor Variant")
                return

if __name__ == "__main__":
    detect_imu_chip()
