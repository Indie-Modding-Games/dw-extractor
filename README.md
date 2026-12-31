# dw-extractor

The disc extractor of [dw-engine](https://github.com/Indie-Modding-Games/dw-engine). `dwx` reads the disc image you
own and writes the content pack the engine plays; it also cooks, checks and packs the content of the mods.

| Folder | What it has |
|---|---|
| [`dwx`](dwx/README.md) | The program: extracting, cooking and checking content |
| [`formats`](formats/README.md) | The library that reads and writes the disc's formats |
| [`polish`](polish/README.md) | The library that smooths the animations of the species, for drawing |
| `engine` | dw-engine, pinned as a submodule: the libraries, the build and the data the tests use |

No game data is in this repository: the tests make their own small discs.

## Build and test

dw-engine pins this repository at `packages/extractor` and builds `dwx` with the game. Here it is built the same way,
inside the pinned engine:

```sh
git clone https://github.com/Indie-Modding-Games/dw-extractor.git
cd dw-extractor
git submodule update --init
git -C engine submodule update --init packages/ui_classic
checks/place_in_engine.sh     # copies the sources into engine/packages/extractor
cd engine
packages/tooling/dev.sh configure -DDWE_DWX_ONLY=ON -DDWE_EXTRACTOR_TESTS=ON \
  -DVCPKG_MANIFEST_DIR="$PWD/packages/extractor"
packages/tooling/dev.sh build --filter dwx --filter formats --filter polish
packages/tooling/dev.sh test --filter dwx --filter formats --filter polish
```

`DWE_DWX_ONLY` builds the extractor without the game, with the few libraries of `vcpkg.json`. Run
`place_in_engine.sh` again after each edit. To work on the engine and the extractor together, edit
`packages/extractor` inside a dw-engine checkout instead.

A change that needs a new engine moves the `engine` submodule here first. A change the game needs is merged here, and
then dw-engine moves its `packages/extractor`.

## License

[MIT](LICENSE).
