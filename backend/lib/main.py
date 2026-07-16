from pallas_py import Controller, Robot, PallasException
from pallas_py import JogMode, FrameType, ZoneEnable
from pallas_py import SharedJog, SharedToolFrame, SharedUserFrame
from pallas_py import SharedZone, SharedIO, SharedGlobalVariable
from pallas_py import SharedLatch, SharedModbusTCP, SharedCommon

controller = Controller()
controller.connect("192.168.12.230")

version = controller.get_sdk_version()

print("version:", version)


controller.disconnect()