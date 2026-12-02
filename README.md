# template_frame

Section-active portals, tiered halls, Vierendeel and cellular box frames, traditional Japanese timber frames (*wagoya*, *hanegi*, *kumimono*, *igeta*), Takenaka Carpentry Tools Museum masterworks (Tōshōdai-ji *Kondō* section, *Daibutsuyō* *sashi-hijiki* hall, Hōryū-ji *shinbashira* five-storey pagoda, *Sa-an* *sukiya* teahouse skeleton), historic European roof & barn frames (*hammerbeam*, *cruck*, *liegender Dachstuhl*, *aisled tithe barn*), regional vernacular wall-and-roof frames (*Fachwerk*, Alpine *Strickbau*, Nordic *stavkirke*, *gasshō-zukuri*), Chinese *Tailiang* + *Juzhe* palace halls, *kakezukuri* cliff stages, and contemporary CNC multi-storey skeletons (cruciform cluster & forked *Gabelstütze* columns). A template of [wood](https://github.com/petrasvestartas/wood), the timber joinery library: its code
lives here, its documentation in wood's docs: [Frame](https://petrasvestartas.github.io/wood/templates_frame.html).

## Build and run on its own

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel 6
ctest --test-dir build -C Release --output-on-failure
./build/templates_frame_1_portal_frames
```

On Windows with Visual Studio the programs are `build\Release\<name>.exe`. They write their scenes to wood's
`data/output/pb/`, which the viewer opens. wood comes from `WOOD_LOCAL` (cache or environment), else `../wood` beside this checkout, else a clone of wood main;
laika_cpp from wood's own rules (`LAIKA_CPP_LOCAL`, a checkout beside wood, or a clone).

## Inside wood

wood holds this repository as the submodule `templates/frame` and builds it with everything else:

```bash
git clone --recursive https://github.com/petrasvestartas/wood.git
cd wood
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target templates_frame_1_portal_frames --parallel 6 && ./build/templates_frame_1_portal_frames
```

## Layout

The paths are wood's, so a header is included the same way in both builds (`#include "src/templates/frame/...`):

- `src/templates/frame/`: the template's classes, guides and their sources
- `examples/`: one program per docs case, `templates_<family>_<n>_<name>.cpp`
- `tests/`: the template's tests, run by ctest

The house style, the class constructor pattern and the floor pattern every template follows are wood's
[CLAUDE.md](https://github.com/petrasvestartas/wood/blob/main/CLAUDE.md).
