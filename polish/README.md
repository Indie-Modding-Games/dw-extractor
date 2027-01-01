# polish

Smooths the animations of the base pack's species and writes how the game draws them. The disc's clips move one pose
per tick, 20 a second; the drawn ones have 60, with weight, feet that stay on the ground and parts that swing. The
models themselves never change: whatever decides something in a fight keeps reading them. The person the player moves,
whose clips are others, keeps them. Nothing it makes can be shared, since it comes from the player's own disc: the game
makes it on the player's machine.

## Public files

- `DrawnClips.hpp`: the clips as they are drawn, their file, and a model's clip with those tracks
- `PolishedClips.hpp`: the pass over a model, its version and the choices made by looking
- `PolishPack.hpp`: the archive with every species' drawn clips, and whether it is the right one

## Diagram

```mermaid
graph LR
  Base[base pack] --> Pack[PolishPack]
  Pack --> Figure[pass/Figure: the parts of the body]
  Figure --> Smooth[pass/SmoothClips] --> Steps[pass/*Step: gesture, hit, home, rest, idle, swing, feet, floor]
  Choices[PolishChoices] --> Steps
  Steps --> Keys[pass/DrawnKeys] --> Clips[DrawnClips] --> Archive[.pak]
```

Attacks that were the same movement twice get one of their own: `GestureStep` draws it from the guard, and the tick of the
blow stays where it was.

## The file of drawn clips

`drawn.clips` in the archive, in a folder with the name the species has in the base pack; little-endian:

| Field | Type |
|---|---|
| `DCLP`, format (1), number of clips | three `u32` |
| each clip: animation id, number of tracks | two `u32` |
| each track: node, path (0 place, 1 turn, 2 scale), number of keys | two `u16`, `u32` |
| its keys' frames, three per tick | `u16` each |
| its keys' values: 4 numbers for a turn (x, y, z, w), 3 for the rest | `f32` each |

The archive's manifest holds `PolishVersion` and the SHA-1 of the models it was made from. Raise the version after any
change to the pass, its choices or this file.

Build and test only this package:

```sh
packages/tooling/dev.sh configure -DDWE_EXTRACTOR_TESTS=ON
packages/tooling/dev.sh build --filter polish
packages/tooling/dev.sh test --filter polish       # its tests (ctest label polish)
```
