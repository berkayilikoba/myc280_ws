cat > /tmp/read_joint_angles.py << 'EOF'
import time
from pymycobot import MyCobot280

mc = MyCobot280("/dev/ttyACM0", 115200)
time.sleep(1)

try:
    while True:
        a = mc.get_angles()
        if isinstance(a, list) and len(a) == 6:
            print("  ".join("J%d: %7.2f" % (i + 1, v) for i, v in enumerate(a)), flush=True)
        else:
            print("okunamadi:", a, flush=True)
        time.sleep(0.2)
except KeyboardInterrupt:
    print("\nkapatildi")
EOF
python3 /tmp/read_joint_angles.py