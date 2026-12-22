# ShapeFlowMaya

`shapeFlow` and `shapeMatching` deformer plugins for Autodesk Maya (2014–2027).

Includes SVD-based polar decomposition (`rotationPart`), corrected moment-matrix orientation in `shapeMatching`, cold-start initialization, complete `attributeAffects` links, and coplanar shape regularization.

<p align="center">
  <img src="docs/ShapeFlow.png" alt="ShapeFlow" width="48%">
  <img src="docs/ShapeMatching.png" alt="ShapeMatching" width="48%">
</p>

## Installation & Usage / 導入と使い方

1. Download [**`ShapeFlowMaya-all-platforms.zip`**](https://github.com/shizuo-kaji/ShapeFlowMaya/releases/latest/download/ShapeFlowMaya-all-platforms.zip) from [GitHub Releases](https://github.com/shizuo-kaji/ShapeFlowMaya/releases/latest).
   - GitHub Actions CI builds binaries for **Windows (`.mll`, Maya 2018–2027)**, **macOS (`.bundle`, Maya 2019–2027; Universal `x86_64` + `arm64` for 2024+)**, and **Linux (`.so`, Maya 2018–2027)**.
   - Linux prebuilt `.so` binaries target EL8+ (glibc 2.28+, e.g., Rocky/RHEL 8/9, Ubuntu 20.04+); on older EL7 systems, build from source with `build.py`.
2. Extract the ZIP and drag and drop `install.mel` into the Maya viewport.
   - On Windows, extract to an ASCII-only folder path (spaces are supported, e.g. `C:/MayaPlugins/...`; Maya's module and Python plugin loaders on Windows do not load from paths containing non-ASCII characters).
3. Select the goal/reference mesh first, Shift-select the target mesh last, and click **Create shapeFlow** or **Create shapeMatching**.
4. Enable **Active** and press **Play / Stop**.
   - Sample scenes (`examples/*.ma`) can be opened from the **Samples** menu in the UI.
- **Updating**: Extract the new Release ZIP (into a separate folder on Windows to avoid locked `.mll` files) and drag and drop the new `install.mel` into Maya. This updates the `.mod` path, shelf button, and UI (if the old plugin is in use in the current scene, restart Maya once). Alternatively, close Maya and overwrite the existing folder.

### 日本語
1. [GitHub Releases](https://github.com/shizuo-kaji/ShapeFlowMaya/releases/latest) から [**`ShapeFlowMaya-all-platforms.zip`**](https://github.com/shizuo-kaji/ShapeFlowMaya/releases/latest/download/ShapeFlowMaya-all-platforms.zip) をダウンロードします（GitHub Actions CI が Windows `.mll` / macOS `.bundle` [2024+ Universal] / Linux `.so` をビルドして同梱）。
   - Linux 版バイナリ（`.so`）は EL8 以降（glibc 2.28+）を対象としています（EL7 環境では `build.py` でソースビルドしてください）。
2. ZIP を展開し、`install.mel` を Maya のビューポートにドラッグ＆ドロップするとモジュールが登録されます（macOS の検疫属性も解除されます）。
   - Windows では非 ASCII 文字（日本語フォルダ名など）を含まないパスへ展開してください（スペースは可。例: `C:/MayaPlugins/...`）。
3. 目標メッシュ → 変形対象メッシュの順に選択し、作成後に **Active** をオンにして再生してください。
   - サンプルシーン（`examples/*.ma`）は UI の **サンプル** メニューから開けます。
- **アップデート方法**: 新しい Release ZIP を展開し（Windows で Maya 起動中は `.mll` ロック回避のため別フォルダへの展開を推奨）、新しい `install.mel` をドラッグ＆ドロップすると `.mod` の参照先・シェルフ・UI が更新されます（現在のシーンで旧ノードを使用中の場合のみ Maya を再起動してください。Maya 終了中なら既存フォルダの上書き展開でも更新できます）。

## Directory Structure

```text
├── include/           # Shared Maya header (mayaHeaders.h)
├── src/               # Plugin sources (shapeFlow.cpp, shapeMatching.cpp)
├── scripts/           # PyMEL-free bilingual UI (ui_shapeFlow.py)
├── plug-ins/<version>/ # Populated by GitHub Releases ZIP (or local build.py); repo stays binary-free
├── icons/             # Shelf icon (shapeFlow.svg)
├── examples/          # Sample scenes (.ma, Maya 2018–2027)
├── docs/              # Example screenshots
├── CMakeLists.txt     # Cross-platform CMake build (Maya 2016–2027)
├── build.py           # Out-of-tree builder
└── install.mel        # Drag-and-drop Maya module installer
```

## Building from Source / ソースからのビルド

```bash
python -X utf8 build.py --maya 2027
```

## Legacy Usage / 従来の起動方法

Existing scenes and scripts remain compatible (`shapeFlow` `0x00000010`, `shapeMatching` `0x00000020`):

```python
import ui_shapeFlow as ui
ui.UI_ShapeFlow()
```

## License

MIT License.
