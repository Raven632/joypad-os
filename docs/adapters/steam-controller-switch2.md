# Steam Controller (2026) on a Nintendo Switch 2

Plays a Nintendo Switch 2 with Valve's Steam Controller of 2026, wirelessly: the controller's own
Puck goes into the USB-A port of a [Waveshare RP2350-USB-A](https://www.waveshare.com/wiki/RP2350-USB-A),
and the board goes into the dock. The console sees a pair of Joy-Con 2 in a charging grip, or a
Switch Pro Controller.

This is an experiment by hobbyists. It has nothing to do with Valve or Nintendo.

The ready firmware, a short guide and the place for questions:
[steam-controller-switch2](https://github.com/Raven632/steam-controller-switch2).

## What works

| | Pair of Joy-Con 2 | Pro Controller |
|---|---|---|
| Buttons and sticks | on a Switch 2 | on a Switch 2 |
| Gyro and vibration | on a Switch 2 | on a Switch 2 |
| Right trackpad | mouse, on a Switch 2 | turns the camera |
| Left trackpad | steps through menus | steps through menus |
| Changing between the two (`JOYCON2_PAIR_SWAP`) | at a PC, on a Switch 2 not yet | at a PC, on a Switch 2 not yet |
| Back buttons that repeat another one | at a PC, on a Switch 2 not yet | at a PC, on a Switch 2 not yet |
| Switching gyro, vibration or trackpad off | at a PC, on a Switch 2 not yet | not tried on hardware yet |
| Settings from a page in a browser | at a PC | at a PC |
| Gyro reset with a back button or from the page | not tried on hardware yet | at a PC, on a Switch 2 not yet |
| Switching the controller off | at a PC, on a Switch 2 not yet | at a PC, on a Switch 2 not yet |
| Waking the console | does not work on a Switch 2 | does not work on a Switch 2 |

**The pair is new and has not been played for long.** With beta 2 a Switch 2 stopped using both halves in the middle
of a game, and once after its own Joy-Con had been attached. A fault that lost commands has been corrected since,
and the next session on a Switch 2 ran for over 40 minutes without a drop-out. One session is no proof. Should it
happen again, press any button: the pair plugs itself in again, which has been tried at a PC only. The Pro
Controller has no such trouble.

Real controllers wake a Switch 2 over Bluetooth, and this board has no radio. While the console slept, the
dock gave the board power, but there was no sign of a USB host, so a signal over the cable reached nobody.

## Controls

Buttons go by their place: the lower one of the four is A on the Steam Controller and B on the
console. The "..." button is Capture, the Steam button is Home.

| Trackpad | Pair of Joy-Con 2 | Pro Controller |
|---|---|---|
| right, finger moves | mouse | turns the camera like the right stick |
| right, click | R, the left button of the mouse | nothing |
| left, finger moves | steps through menus like the D-pad | the same |
| left, click | A | A |

Only two combinations stay on the controller, so that nothing happens by accident in a game. Both
buttons have to be held for a whole second:

| Hold | |
|---|---|
| L4, then "..." | changes between the pair and the Pro Controller. The board restarts, which takes two or three seconds, and remembers it |
| Steam and Y | switches the controller off. The Steam button switches it on again |

L4 has to be down before "..." is pressed. When Steam is pressed first and the console is awake, it
takes that for a press of Home and may open its menu.

Everything else is chosen on a page in a browser, with the board at a PC: gyro, vibration and the
right trackpad on or off, what each back button repeats, the tunes and how loud they are. A back button
can also put the gyroscope straight: a short press turns back to the center, and while it is held the aim
stays where it is, so that one can sit down in another way. It also shows
the battery of the controller and, live, what is pressed on it, how it is held and what the console gets out of that.
Each mode is another USB device, so the browser asks once for each. The page is a part of
[steam-controller-switch2](https://github.com/Raven632/steam-controller-switch2), opens at
https://raven632.github.io/steam-controller-switch2/ and needs WebHID, which
Chrome and Edge have on a computer. The reports it uses are in
`src/usb/usbd/switch_pro/switch_setup.h`. The board saves at once and uses the same settings in both modes.

Without `JOYCON2_PAIR_SWAP` L4 changes nothing. The ordinary firmware of the board
(`joypad_usb_rp2350usba`) has the Pro Controller and a single right Joy-Con 2, and the same
combination changes between them. It has no settings. It also has the hotkeys of Joypad OS, which this one leaves out: "+" with
D-pad up swaps the shoulder buttons, "-" with the D-pad changes what the D-pad does, and both are
remembered.

## The light

| Pair of Joy-Con 2 | |
|---|---|
| cyan | the console has not connected a half yet, or it sleeps in the dock |
| orange | one half is connected |
| blue | both are connected |
| green | the mouse is in use |
| white | the console sleeps, or it has stopped asking the pair: press any button, and the pair plugs itself in again |
| white, blinking | trying to wake it |
| red | it did not wake up |
| any of these, slowly brighter and darker | the Steam Controller is not connected |

| Pro Controller | |
|---|---|
| magenta | in use, or waiting for the console |
| blue | the console sleeps |
| green | the signal to wake it has been sent |
| red | it does not allow the signal, or it did not wake up |

Should the firmware ever hang, the board restarts by itself after some seconds.

## Building

```bash
git submodule update --init --recursive
cmake -S src -B build -DFAMILY=rp2350 -DPICO_BOARD=waveshare_rp2350_usb_a -DJOYCON2_PAIR_SWAP=ON
cmake --build build --target joypad_usb_rp2350usba_pair
```

Hold BOOT, press RESET, let go of BOOT, and copy `build/joypad_usb_rp2350usba_pair.uf2` to the drive
that appears.

| Option | |
|---|---|
| `JOYCON2_PAIR_SWAP` | a Pro Controller in the same firmware |
| `JOYCON2_PAIR_TUNES` | the Steam Controller plays a short tune when it comes, another one in each mode. One before Steam + Y switches it off can be chosen, too. A low battery has a signal of its own, at 20, 10 and 5 %. Nothing of this is played while vibration is switched off. As a pair it also plays when the console searches for controllers, that always |
| `JOYCON2_PAIR_DIARY` | notes in the flash about what a console does, to be read at a PC. For developers |
| `JOYCON2_PAIR_TRIAL` | counters, and back to the bootloader after 20 seconds without a host. For developers |
| `JOYCON2_PAIR_TRACE` | with `JOYCON2_PAIR_TRIAL`: also the last steps of core 1. For developers |

The tests run on a PC: `make -C tests`.

## How it works

The RP2350 has one USB device controller, and it answers for one address. Core 1 listens to the wire,
sees which address a token is for, and gives the controller the buffers of that device before the
token ends. That makes a hub with two controllers behind it. Core 0 runs the USB host for the Puck
and everything else.

- `src/usb/usbd/hub/` is the hub, `src/usb/usbd/joycon2/` the Joy-Con 2, `src/usb/usbd/switch_pro/`
  the Pro Controller
- `src/usb/usbh/hid/devices/vendors/valve/` reads the Steam Controller
- `tests/` has PC tests for all of it

## Thanks

- [Joypad OS](https://github.com/joypad-ai/joypad-os), on which all of this is built
- [switch-pico](https://github.com/jyapayne/switch-pico) for the idea of several devices on one USB controller
- [GP2040-CE](https://github.com/OpenStickCommunity/GP2040-CE) for descriptors and replies that consoles accept
- libjoycon2 for the mouse and the motion data
- [switch2_controller_research](https://github.com/ndeadly/switch2_controller_research) for the protocol of the Switch 2
- [SDL](https://github.com/libsdl-org/SDL) for the protocol of the Steam Controller
