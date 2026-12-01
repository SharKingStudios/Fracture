# Fracture - The Infinitely Chainable MIDI Keyboard

### A modular keyboard where every two-octave section is its own synth module.

Fracture is an ESP32-S3-based MIDI keyboard designed to grow by connecting more keyboard sections. Each board provides two octaves of hall-effect keys, function keys, local audio hardware, and addressable LEDs; together, the chain behaves as one larger instrument.

Boards share note events over RS-485, while USB MIDI lets a computer see the complete keyboard through a single connected module.

I wanted a MIDI keyboard that was configurable beyond its original layout. Off-the-shelf keyboards generally do not let you add new sections or treat each section as part of a larger instrument. It was built to be slightly over-engineered and feature creep got the best of me.

> **Where this project is at:** Built and working! Currently working on a demo.

## Renders

<p align="center">
  <img src="./Renders/Render-Top.png" alt="Top render of a Fracture module" width="100%" />
  <img src="./Renders/Render-Back.png" alt="Rear render of a Fracture module" width="100%" />
  <img src="./Renders/Render-Back-Side.png" alt="Angled rear render of a Fracture module" width="100%" />
  <img src="./Renders/PCB-Render-Back.png" alt="Back PCB render" width="100%" />
  <img src="./Renders/PCB-Render-Top.png" alt="Top PCB render" width="100%" />
  <img src="./Renders/Schematic-Root.png" alt="Root schematic" width="100%" />
  <img src="./Renders/Schematic-Analog-Input.png" alt="Analog-input schematic" width="100%" />
  <img src="./Renders/Schematic-Audio-Output.png" alt="Audio-output schematic" width="100%" />
  <img src="./Renders/irl.png" alt="Assembled Fracture keyboard" width="100%" />
</p>

## Hardware Specifications

| Specification | Details |
| :--- | :--- |
| Microcontroller | ESP32-S3 |
| Keys per module | 24 hall-effect note keys and 8 function keys |
| Expansion bus | RS-485 with left/right neighbor-sense pins |
| USB | USB MIDI for the connected keyboard chain |
| LEDs | 45 WS2812 addressable LEDs per module |
| Audio | ES9023P I2S DAC at 44.1 kHz stereo and a local buzzer |
| Controls | Rotary encoder |

The complete bill of materials is available in [BOM.csv](./BOM.csv).

<p align="center">
  <img src="./Renders/Render-Long-Top.png" alt="Render of multiple connected Fracture modules" width="100%" />
</p>

## Firmware

The keyboard firmware and flashing material are in [`Firmware/`](./Firmware/). For the current flashing steps and song-mode settings, see [`Firmware/Fracture_Keyboard/SONG_MODE.md`](./Firmware/Fracture_Keyboard/SONG_MODE.md).

## Contributing

Ideas, improvements, and constructive roasting are welcome. Open an issue, submit a pull request, or suggest a new expansion idea.

<p align="center">
  <img src="./Renders/Fracture%20Zine%20Poster.png" alt="Fracture zine poster" width="100%" />
</p>

## Disclaimer

If you somehow mess up the RS-485 bus or misconfigure power and let the smoke out, that's on you.

## License

This project is released under the [MIT License](./LICENSE).

<p align="center">
  <img src="./Renders/Render-Long-Side.png" alt="Long side render of connected Fracture modules" width="100%" />
</p>
