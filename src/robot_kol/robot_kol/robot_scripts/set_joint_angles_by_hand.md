cat > /tmp/set_joint_angles_by_hand.py << 'EOF'
import sys, time, select
from pymycobot import MyCobot280 as MC

mc = MC("/dev/ttyACM0", 115200)
time.sleep(1)
PAY = 15
SIRA = [int(x) for x in sys.argv[1:]] or [6, 5, 4, 3, 2, 1]

lim = {}
for j in range(1, 7):
    lo, hi = mc.get_joint_min_angle(j), mc.get_joint_max_angle(j)
    lim[j] = (lo + PAY, hi - PAY)

def ac(j):
    a = mc.get_angles()
    return a[j-1] if a and a != -1 else None

def uygun(j, v):
    return v is not None and lim[j][0] <= v <= lim[j][1]

gevsek = None
try:
    for j in SIRA:
        lo, hi = lim[j]
        print("\n=== Eklem %d | guvenli aralik: %.0f .. %.0f | simdi: %s" % (j, lo, hi, ac(j)))
        s = input("Kolu TUT. Enter: gevset, s+Enter: atla > ").strip().lower()
        if s == "s":
            continue
        mc.release_servo(j)
        gevsek = j
        print("Eklem %d GEVSEK. Yavasca ayarla, bitince Enter (kilitler)." % j)
        while True:
            v = ac(j)
            durum = "UYGUN" if uygun(j, v) else "ARALIK DISI"
            sys.stdout.write("\r\x1b[K  eklem %d: %s   [%s]" % (j, "%.1f" % v if v is not None else "?", durum))
            sys.stdout.flush()
            if select.select([sys.stdin], [], [], 0.3)[0]:
                sys.stdin.readline()
                v = ac(j)
                if uygun(j, v):
                    mc.focus_servo(j)
                    gevsek = None
                    time.sleep(0.5)
                    print("\n  kilitlendi: eklem %d = %s" % (j, ac(j)))
                    break
                print("\n  ARALIK DISI, KILITLENMEDI. Eklem hala gevsek, kolu tut ve araliga getir.")
except KeyboardInterrupt:
    print("\nDurduruldu.")
    if gevsek and uygun(gevsek, ac(gevsek)):
        mc.focus_servo(gevsek)
        print("Eklem %d kilitlendi." % gevsek)
    elif gevsek:
        print("UYARI: eklem %d GEVSEK ve aralik disi. Kolu tut!" % gevsek)
print("\nacilar:", mc.get_angles(), "hata:", mc.get_error_information())
EOF


python3 /tmp/set_joint_angles_by_hand.py