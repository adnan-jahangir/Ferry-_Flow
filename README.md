# FerryFlow

This is our Computer Graphics final project at IIUC. It is a 3D ferry game made with C++, OpenGL and GLUT.

You drive a passenger ferry from Sandwip to Sitakunda. First passengers get on, then you leave the harbour, cross the sea, and try to park the ferry at the other harbour without hitting anything. After that you take new passengers back.

## What we made
- Sea with moving waves, and the ferry moves up/down and tilts with the waves
- Harbours, small islands, buoys, a lighthouse
- Other ships on the sea (container ship, car carrier, yacht, fishing boat)
- 4 weather types: clear day, sunset, rain, night storm
- 4 camera views
- Instrument panel with speed, heading, radar etc.
- Passengers board and leave the ferry
- Sound (only works on Windows)

## How to run
You need g++ and freeglut installed.

Windows:
```
g++ -O2 ferryflow3d.cpp -o ferryflow3d -lfreeglut -lopengl32 -lglu32 -lwinmm
```
Linux:
```
g++ -O2 ferryflow3d.cpp -o ferryflow3d -lglut -lGLU -lGL
```
Then run `ferryflow3d`.

## Controls
- W / S : engine forward / back
- A / D : turn left / right
- E : leave the harbour
- C : change camera
- T : change weather
- H : horn
- R : restart
- F1 : show all controls

## Notes
- If you put a file named `ferry.obj` in the same folder, the game can use it as the ferry model (press O).
- All textures and sounds are made in code, so no extra files are needed.


## 🎥 Project Demo
<img width="1672" height="941" alt="FerryFlow_ IIUC Harbor Simulation" src="https://github.com/user-attachments/assets/f0fde5b6-67c8-45e0-a427-611bf8a05f93" />
▶ [Watch Full Gameplay on YouTube](https://youtu.be/d5QT8R746DY)

