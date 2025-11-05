from machine import Pin, I2C
import time
import math

# 初始化I2C
i2c = I2C(scl=Pin(1), sda=Pin(2))
devices = i2c.scan()
print("找到的I2C设备:", [hex(addr) for addr in devices])

if 0x68 not in devices:
    print("错误：未找到MPU6050！")
    exit()

MPU6050_ADDR = 0x68

class MPU6050:
    def __init__(self, i2c, addr=MPU6050_ADDR):
        self.i2c = i2c
        self.addr = addr
        self.i2c.writeto_mem(self.addr, 0x6B, b'\x00')
        time.sleep(0.1)
        print("MPU6050初始化成功")
    
    def read_raw_data(self, addr):
        data = self.i2c.readfrom_mem(self.addr, addr, 2)
        value = (data[0] << 8) | data[1]
        return value - 65536 if value > 32768 else value
    
    def get_accel_data(self):
        accel_x = self.read_raw_data(0x3B) / 16384.0
        accel_y = self.read_raw_data(0x3D) / 16384.0
        accel_z = self.read_raw_data(0x3F) / 16384.0
        return accel_x, accel_y, accel_z
    
    def get_gyro_data(self):
        gyro_x = self.read_raw_data(0x43) / 131.0
        gyro_y = self.read_raw_data(0x45) / 131.0
        gyro_z = self.read_raw_data(0x47) / 131.0
        return gyro_x, gyro_y, gyro_z
    
    def get_angles(self):
        accel_x, accel_y, accel_z = self.get_accel_data()
        pitch = math.atan2(accel_y, math.sqrt(accel_x**2 + accel_z**2)) * 180/math.pi
        roll = math.atan2(-accel_x, math.sqrt(accel_y**2 + accel_z**2)) * 180/math.pi
        return pitch, roll

def calibrate_sensor(mpu, samples=50):
    """传感器校准，获取初始值"""
    print("正在进行传感器校准...")
    
    accel_sum = [0, 0, 0]
    angle_sum = [0, 0]
    
    for i in range(samples):
        accel_data = mpu.get_accel_data()
        pitch, roll = mpu.get_angles()
        
        accel_sum[0] += accel_data[0]
        accel_sum[1] += accel_data[1]
        accel_sum[2] += accel_data[2]
        angle_sum[0] += pitch
        angle_sum[1] += roll
        
        time.sleep(0.05)
    
    # 计算平均值
    init_accel = [accel_sum[0]/samples, accel_sum[1]/samples, accel_sum[2]/samples]
    init_angles = [angle_sum[0]/samples, angle_sum[1]/samples]
    
    print(f"校准完成 - 初始加速度: {init_accel[0]:.2f}, {init_accel[1]:.2f}, {init_accel[2]:.2f}")
    print(f"初始角度: 俯仰{init_angles[0]:.1f}°, 横滚{init_angles[1]:.1f}°")
    
    return init_accel, init_angles

def detect_behavior(accel_data, pitch, roll, init_accel, init_angles):
    accel_x, accel_y, accel_z = accel_data
    
    # 计算相对于初始值的加速度变化
    accel_diff_x = abs(accel_x - init_accel[0])
    accel_diff_y = abs(accel_y - init_accel[1])
    accel_diff_z = abs(accel_z - init_accel[2])
    accel_magnitude = math.sqrt(accel_diff_x**2 + accel_diff_y**2 + accel_diff_z**2)
    
    # 计算相对于初始值的角度变化
    pitch_diff = abs(pitch - init_angles[0])
    roll_diff = abs(roll - init_angles[1])
    

    if pitch_diff < 15 and roll_diff < 15:
        posture = "站立"
    elif 15 <= pitch_diff <= 45:
        posture = "坐下"
    else:
        posture = "趴下"
    

    if accel_magnitude > 2.0:
        motion = "跳跃"
    elif accel_magnitude > 1.2:
        motion = "奔跑"
    elif accel_magnitude > 0.5:
        motion = "行走"
    else:
        motion = "静止"
    
 
    if motion == "跳跃":
        return "跳跃"
    elif motion == "奔跑":
        return "奔跑"
    elif motion == "行走":
        return "行走"
    else:
        return posture

# 主程序
try:
    mpu = MPU6050(i2c)
    
  
    init_accel, init_angles = calibrate_sensor(mpu)
    
    print("\n开始监测犬只行为...")
    print("初始状态: 站立")
    print("时间  行为    加速度变化 俯仰角变化 横滚角变化")
    print("-" * 50)
    
    while True:
        try:
            accel_data = mpu.get_accel_data()
            pitch, roll = mpu.get_angles()
            
            behavior = detect_behavior(accel_data, pitch, roll, init_accel, init_angles)
            
       
            accel_diff = math.sqrt(
                (accel_data[0]-init_accel[0])**2 + 
                (accel_data[1]-init_accel[1])**2 + 
                (accel_data[2]-init_accel[2])**2
            )
            pitch_diff = abs(pitch - init_angles[0])
            roll_diff = abs(roll - init_angles[1])
            
            current_time = time.ticks_ms() // 1000
            print(f"{current_time:<6} {behavior:<6} {accel_diff:<8.2f} {pitch_diff:<8.1f} {roll_diff:<8.1f}")
            
            time.sleep(0.5)
            
        except Exception as e:
            print(f"读取错误: {e}")
            time.sleep(1)
            
except Exception as e:
    print(f"初始化失败: {e}")