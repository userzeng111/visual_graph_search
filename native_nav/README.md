# native_nav — C++/PCL/VTK 车辆导航核心

对齐 BoxSegement 的 PCL 1.12.1 + VTK 9.1 环境。

## 构建

```bat
cmake -S native_nav -B native_nav/build -G "Visual Studio 17 2022" -A x64
cmake --build native_nav/build --config Release -j 8
```

产物：`native_nav/build/bin/Release/pcdnav_cli.exe`

运行时 PATH 需包含：
- `D:\DevTools\PCL 1.12.1\bin`
- `D:\DevTools\PCL 1.12.1\3rdParty\VTK\bin`
- `D:\DevTools\PCL 1.12.1\3rdParty\Boost\bin`

## CLI

```bat
pcdnav_cli --pcd <map.pcd> --resolution 0.2 --voxel 0.15
pcdnav_cli --pcd <map.pcd> --debug          :: VTK 分步弹窗
pcdnav_cli --pcd <map.pcd> --start x,y --goal x,y --vehicle 2,1,1.5,0.5
```

流程：体素降采样 → **XY 体素切块取低分位地面候选** → 拟合贴近 XY 的单一局部平面 → 车高相对平面归零 → 分层代价图 → 栅格 A*。

实测 park：约 **0.8 s**（无 VTK 弹窗）。

## Electron

见 `../electron_app/`。网络恢复后：

```bat
cd D:\DevTools\electron
:: 确保 node 在 PATH
npm install electron@31.3.1
set PCDNAV_CLI=D:\WorkSpace\...\native_nav\build\bin\Release\pcdnav_cli.exe
cd ..\electron_app
D:\DevTools\electron\node_modules\.bin\electron .
```
