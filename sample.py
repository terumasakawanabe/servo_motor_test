from gs2d import SerialInterface, KondoICS
import time
# Initialize
si = SerialInterface(device="COM8")
kondo = KondoICS(si, version="3.0")

# Enable torque
# kondo.set_torque_enable(True, sid=0)

for i in range(11):
  angle = i * 20 - 100
  print('Angle:', angle, 'deg')
  kondo.set_target_position(angle, sid=0)
  time.sleep(0.5)
  kondo.set_target_position(angle, sid=8)
  time.sleep(0.5)

# Disable torque
# kondo.set_torque_enable(False, sid=0)

# Close
kondo.close()
si.close()