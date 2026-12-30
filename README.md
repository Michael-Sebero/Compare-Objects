## Compare Objects
This python script compares sizes of different objects based off of XYZ values in a 3D interactive space.

## Requirements
```
sudo pacman -S tk
```

## Usage
```
python3 compare-objects.py
```
Sizes use the unit picked in the form, or carry their own: `6ft`, `5'10"`, `30cm`. Press Enter to add the object.

| Input | Action |
| --- | --- |
| Drag empty space, or middle-drag anywhere | Orbit |
| Scroll | Zoom |
| Drag an object | Move it |
| Shift + drag an object | Raise / lower it |
| Arrow keys / WASD | Nudge the selected object |
| Q / E | Raise / lower the selected object |
| Delete / Backspace | Remove the selected object |
| U | Switch between metric and ft·in |
| R | Reset the layout and camera |

To load objects at startup, add them to `OBJECTS` at the bottom of the script.

<p align="center">
	<img src="https://i.postimg.cc/cLXvSYF3/Screenshot-20260808-121558.png" />
</p>
