"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai import hyundaican, hyundaicanfd
from opendbc.car.hyundai.values import HyundaiFlags, Buttons, CANFD_CAR
from opendbc.sunnypilot.car.intelligent_cruise_button_management_interface_base import IntelligentCruiseButtonManagementInterfaceBase

ButtonType = structs.CarState.ButtonEvent.Type
SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState

# A cruise button used as an *increment* has to be pressed and released, not held.
#
# Measured on a non-SCC Optima across two drives:
#   1 frame per press   -> 1049 frames, zero setpoint changes. CLU11 is 50Hz, so a
#                          single frame asserts the button for ~20ms; too short to latch.
#   25 copies at 10Hz   -> works for sporadic presses, but when the planner wants a
#                          *sustained* change it emits ~250 frames/s against a 50Hz
#                          message. The button is then never released, the BCM sees
#                          one long press and decrements once: 1225 SET_DECEL frames
#                          over 4s left the setpoint pinned while a lead closed.
#
# So emulate a real press: assert the button for PRESS_FRAMES consecutive control
# frames, then stay silent for RELEASE_FRAMES so the car's own CLU11 (button idle)
# is seen on the bus, and only then allow the next press.
PRESS_FRAMES = 15    # 150ms at 100Hz, a human-length press
RELEASE_FRAMES = 10  # 100ms released, so consecutive presses are distinct events

BUTTONS = {
  SendButtonState.increase: Buttons.RES_ACCEL,
  SendButtonState.decrease: Buttons.SET_DECEL,
}


class IntelligentCruiseButtonManagementInterface(IntelligentCruiseButtonManagementInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.press_frames_left = 0
    self.release_frames_left = 0
    self.press_button = None

  def create_can_mock_button_messages(self, packer, CS, send_button) -> list[CanData]:
    # Pure emitter. All press/release timing lives in update(), which runs on every
    # control frame; this just puts one CLU11 on the bus per frame of a live press.
    return [hyundaican.create_clu11(packer, self.frame, CS.clu11, send_button, self.CP)]

  def create_canfd_mock_button_messages(self, packer, CS, CAN, send_button) -> list[CanData]:
    can_sends = []
    if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
      # TODO: resume for alt button cars
      pass
    else:
      if (self.frame - self.last_button_frame) * DT_CTRL > 0.2:
        self.button_frame += 1
        button_counter_offset = [1, 1, 0, None][self.button_frame % 4]
        if button_counter_offset is not None:
          for _ in range(20):
            can_sends.append(hyundaicanfd.create_buttons(packer, self.CP, CAN, (CS.buttons_counter + button_counter_offset) % 0xF, send_button))
          self.last_button_frame = self.frame

    return can_sends

  def update_icbm(self, CS, CC_SP, packer, frame, last_button_frame, CAN) -> list[CanData]:
    can_sends = []
    self.CC_SP = CC_SP
    self.ICBM = CC_SP.intelligentCruiseButtonManagement
    self.frame = frame
    self.last_button_frame = last_button_frame

    # The press/release state machine advances on every control frame, and the
    # button is latched when a press begins. A press therefore runs its full length
    # in wall-clock time even when the planner's request pulses -- which it does:
    # measured at 10Hz on/off, which previously reached the bus as 14ms taps and
    # never moved the setpoint once across an 11 second decrease request.
    requested = self.ICBM.sendButton
    requesting = requested != SendButtonState.none

    if self.release_frames_left > 0:
      self.release_frames_left -= 1
      self.press_button = None
    elif self.press_frames_left > 0:
      self.press_frames_left -= 1
      if self.press_frames_left == 0:
        self.release_frames_left = RELEASE_FRAMES
    elif requesting:
      # idle and a button is wanted: begin a press and latch which one
      self.press_frames_left = PRESS_FRAMES
      self.press_button = requested

    if self.press_button is not None and self.press_frames_left > 0:
      send_button = BUTTONS[self.press_button]

      if self.CP.carFingerprint in CANFD_CAR:
        can_sends.extend(self.create_canfd_mock_button_messages(packer, CS, CAN, send_button))
      else:
        can_sends.extend(self.create_can_mock_button_messages(packer, CS, send_button))

    return can_sends
