# ============================================================
# I2C 扫描测试（独立单文件，不依赖 config.py / pca9685.py）
# 接线：K230 IO32=SCL, IO33=SDA -> I2C0
# ============================================================

from machine import I2C, FPIOA

I2C_ID = 0
I2C_SCL_PIN = 32
I2C_SDA_PIN = 33
I2C_FREQ = 100000
PCA9685_ADDR = 0x40


def create_i2c():
    fpioa = FPIOA()
    fpioa.set_function(I2C_SCL_PIN, FPIOA.IIC0_SCL, pu=1)
    fpioa.set_function(I2C_SDA_PIN, FPIOA.IIC0_SDA, pu=1)
    return I2C(I2C_ID, freq=I2C_FREQ)

def main():
    # 1) 配置 I2C0 引脚并初始化
    try:
        i2c = create_i2c()
        print("[OK] I2C%d 初始化成功 (IO%d=SCL, IO%d=SDA)" %
              (I2C_ID, I2C_SCL_PIN, I2C_SDA_PIN))
    except Exception as e:
        print("[FAIL] I2C 初始化失败: %s" % e)
        return

    # 2) 扫描设备
    try:
        devices = i2c.scan()
    except Exception as e:
        print("[FAIL] I2C 扫描失败: %s" % e)
        return

    # 3) 打印结果
    if not devices:
        print("[WARN] 没有扫描到任何 I2C 设备！")
        print("       请检查：SCL->IO32, SDA->IO33, VCC->3.3V, GND 共地")
        print("       SDA/SCL 需要上拉到 3.3V（常用 4.7k~10k）")
        return

    print("[OK] 扫描到 %d 个设备:" % len(devices))
    for addr in devices:
        print("    0x%02X (%d)" % (addr, addr))

    if PCA9685_ADDR in devices:
        print("[OK] 发现 PCA9685（默认地址 0x40）")
    else:
        print("[WARN] 未发现 PCA9685（0x40）！")
        print("       实际扫描到: %s" % [hex(a) for a in devices])


if __name__ == "__main__":
    main()
