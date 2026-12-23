# -*- coding: utf-8 -*-
from __future__ import print_function, division, unicode_literals

"""
PyMEL-free bilingual (EN / JP) UI for ShapeFlow & ShapeMatching plugins (Maya 2014 - 2027).

Legacy usage:
    import ui_shapeFlow as ui
    ui.UI_ShapeFlow()
"""

import os
import maya.cmds as cmds

DEFORMER_TYPES = ["shapeFlow", "shapeMatching"]
OPT_LANG = "kaji_maya_ui_lang"

_TEXT = {
    "en": {
        "title": "ShapeFlow / ShapeMatching",
        "how_title": "How to Use",
        "how_body": (
            "1. Select the goal/reference mesh first (same vertex count as target).\n"
            "2. Shift-select the target mesh last, then click a Create button.\n"
            "3. Enable 'Active' and click 'Play / Stop' (timeline playback steps the solver).\n"
            "4. Rewind the timeline or click 'Reset' to restore the initial shape."
        ),
        "create_flow": "Create shapeFlow",
        "create_match": "Create shapeMatching",
        "play": "Play / Stop",
        "rewind_reset": "<< Rewind & Reset",
        "step_fwd": "Step +1",
        "open_sample_btn": "Open Sample Scene",
        "refresh": "Refresh",
        "lang_btn": "日本語",
        "sel_goal": "Select Goal",
        "sel_target": "Target",
        "select": "Select",
        "reset": "Reset",
        "snapshot": "Snapshot",
        "delete": "Delete",
        "empty": "No shapeFlow or shapeMatching nodes in the current scene.",
        "sel_none": "Selection: none (select goal mesh -> Shift-select target mesh last)",
        "sel_one": "Selection: {0} (Shift-select target mesh last)",
        "sel_ready": "Ready: Goal = {0} ({2}v)  ->  Target = {1} ({2}v)",
        "sel_mismatch": "Vertex mismatch: Goal = {0} ({1}v) != Target = {2} ({3}v)",
        "card_conn": "Goal: {0}  ->  Target: {1}",
        "warn_sel": "Select the goal mesh first, then Shift-select the target mesh to deform.",
        "warn_vcount_mismatch": "Vertex count mismatch: goal has {0} vertices, target has {1} vertices. Both meshes must have the same vertex count.",
        "warn_no_goal": "No goal mesh is connected to {0}.startShape.",
        "warn_no_target": "No target mesh is connected to {0}.",
        "warn_missing": "Plugin '{0}' could not be loaded for Maya {1}. Build it with 'python build.py'.",
        "msg_created": "Created {0}: {1}",
        "msg_sel_goal": "Selected goal mesh '{0}'.",
        "msg_sel_target": "Selected target mesh '{0}'.",
        "menu_create": "Plugin",
        "menu_samples": "Samples",
        "menu_help": "Help",
        "menu_help_guide": "Usage Guide...",
        "help_win_title": "ShapeFlow / ShapeMatching - Usage Guide",
        "close": "Close",
        "help_detail": (
            "ShapeFlow / ShapeMatching - Usage Guide\n"
            "=======================================\n\n"
            "1. Creating a Node\n"
            "  - First select the goal (reference) mesh. It must have the same vertex count\n"
            "    and topology as the target mesh.\n"
            "  - Shift-select the target mesh to deform last.\n"
            "  - Click 'Create shapeFlow' or 'Create shapeMatching'.\n\n"
            "2. Running the Simulation\n"
            "  - Enable 'Active' on the node card.\n"
            "  - Press 'Play / Stop' (or Maya's timeline Play button).\n"
            "  - The solver advances one step each time the timeline frame increases.\n"
            "    Scrubbing back to the start frame or clicking 'Reset' restores the rest shape.\n"
            "  - Click 'Select Goal' to select and edit/sculpt the goal mesh live.\n\n"
            "3. Node Types & Parameters\n"
            "  - shapeFlow: Gradient-flow evolution balancing surface fairness and shape matching.\n"
            "    * Delta: Integration time step size per frame.\n"
            "    * Shape Matching: Strength pulling toward the goal shape.\n"
            "  - shapeMatching: Iterative rigid/elastic shape-matching dynamics.\n"
            "    * Delta: Integration time step size per frame.\n"
            "    * Stiffness: Strength of the elastic restoration toward the goal.\n"
            "    * Attenuation: Velocity damping factor (0 = strong damping, 1 = undamped).\n"
            "  - Envelope: Overall blend factor (0 = rest pose, 1 = full deformation)."
        ),
        "confirm_sample": "Open sample scene '{0}'?\nUnsaved changes in the current scene will be lost.",
        "warn_no_sample": "Sample scene not found: {0}",
        "msg_snapshot": "Saved snapshot mesh: {0}",
        "warn_no_target_snap": "No deformed target mesh found on {0} to snapshot.",
        "menu_unkey_sample": "Release Sample Keys",
        "msg_keys_released": "Released animation keys on {0} item(s) and moved to frame {1}.",
    },
    "ja": {
        "title": "ShapeFlow / ShapeMatching",
        "how_title": "使い方",
        "how_body": (
            "1. 目標（参照）メッシュを選択します（変形対象と同一頂点数）。\n"
            "2. 最後に変形対象メッシュを Shift+選択し、「作成」を押します。\n"
            "3. 「Active」をオンにし、「再生 / 停止」でタイムラインを再生します。\n"
            "4. タイムラインを戻すか「リセット」を押すと初期形状に戻ります。"
        ),
        "create_flow": "shapeFlow を作成",
        "create_match": "shapeMatching を作成",
        "play": "再生 / 停止",
        "rewind_reset": "<< 最初に戻してリセット",
        "step_fwd": "+1 フレーム",
        "open_sample_btn": "サンプルシーンを開く",
        "refresh": "更新",
        "lang_btn": "EN",
        "sel_goal": "目標選択",
        "sel_target": "対象選択",
        "select": "選択",
        "reset": "リセット",
        "snapshot": "形状を複製保存",
        "delete": "削除",
        "empty": "シーン内に shapeFlow / shapeMatching ノードがありません。",
        "sel_none": "選択中: なし（目標メッシュ → 最後に変形対象メッシュを選択）",
        "sel_one": "選択中: {0}（最後に変形対象メッシュを Shift+選択）",
        "sel_ready": "準備完了: 目標 = {0} ({2}頂点)  →  対象 = {1} ({2}頂点)",
        "sel_mismatch": "頂点数不一致: 目標 = {0} ({1}頂点) != 対象 = {2} ({3}頂点)",
        "card_conn": "目標: {0}  →  対象: {1}",
        "warn_sel": "目標メッシュを選択し、最後に変形対象メッシュを Shift+選択してください。",
        "warn_vcount_mismatch": "頂点数が一致しません（目標: {0}頂点、対象: {1}頂点）。同じ頂点数のメッシュを選択してください。",
        "warn_no_goal": "{0}.startShape に目標メッシュが接続されていません。",
        "warn_no_target": "{0} に対象メッシュが接続されていません。",
        "warn_missing": "プラグイン '{0}' を Maya {1} で読み込めませんでした。'python build.py' でビルドしてください。",
        "msg_created": "{0} を作成しました: {1}",
        "msg_sel_goal": "目標メッシュ '{0}' を選択しました。",
        "msg_sel_target": "対象メッシュ '{0}' を選択しました。",
        "menu_create": "Plugin",
        "menu_samples": "サンプル",
        "menu_help": "ヘルプ",
        "menu_help_guide": "使い方ガイド...",
        "help_win_title": "ShapeFlow / ShapeMatching - 使い方ガイド",
        "close": "閉じる",
        "help_detail": (
            "ShapeFlow / ShapeMatching - 使い方ガイド\n"
            "========================================\n\n"
            "1. ノードの作成\n"
            "  - 最初に目標（参照）メッシュを選択します。変形対象と同じ頂点数・\n"
            "    トポロジである必要があります。\n"
            "  - 最後に Shift キーを押しながら変形対象メッシュを選択します。\n"
            "  - 「shapeFlow を作成」または「shapeMatching を作成」を押します。\n\n"
            "2. シミュレーションの実行\n"
            "  - カード内の「Active」をオンにします。\n"
            "  - 「再生 / 停止」（または Maya のタイムライン再生ボタン）を押します。\n"
            "  - タイムラインが進むごとに 1 ステップずつ変形が更新されます。\n"
            "    フレームを戻すか「リセット」を押すと初期形状に復帰します。\n"
            "  - 「目標メッシュ選択」から目標メッシュを選んで編集・スカルプトすることもできます。\n\n"
            "3. ノードの種類と主なパラメータ\n"
            "  - shapeFlow: 勾配流による変形（表面の滑らかさと形状一致のバランス）。\n"
            "    * Delta: 1 フレームあたりの時間刻み幅。\n"
            "    * Shape Matching: 目標形状へ近づける強さ。\n"
            "  - shapeMatching: 反復型の弾性シェイプマッチング。\n"
            "    * Delta: 1 フレームあたりの時間刻み幅。\n"
            "    * Stiffness: 目標形状へ戻る弾性の強さ。\n"
            "    * Attenuation: 速度の減衰係数（小さいほど強く減衰）。\n"
            "  - Envelope: 全体の適用率（0 = 元形状、1 = 最大変形）。"
        ),
        "confirm_sample": "サンプルシーン '{0}' を開きますか？\n現在のシーンの未保存の変更は失われます。",
        "warn_no_sample": "サンプルシーンが見つかりません: {0}",
        "msg_snapshot": "形状スナップショットを複製保存しました: {0}",
        "warn_no_target_snap": "{0} に複製対象メッシュが見つかりません。",
        "menu_unkey_sample": "サンプルのキー解除",
        "msg_keys_released": "{0} 件のアニメーションキーを解除しフレーム {1} へ移動しました。",
    },
}

_ANN = {
    "en": {
        "refresh": "Reload the list of shapeFlow and shapeMatching nodes in the current scene.",
        "lang_btn": "Switch UI language between English and Japanese.",
        "help_btn": "Open the detailed usage and parameter guide.",
        "create_flow": "Create a shapeFlow node (select goal mesh first, then Shift-select target mesh).",
        "create_match": "Create a shapeMatching node (select goal mesh first, then Shift-select target mesh).",
        "play": "Start or stop Maya timeline playback to advance the simulation.",
        "rewind_reset": "Stop playback, rewind timeline to start frame, and reset all shapeFlow/shapeMatching nodes.",
        "step_fwd": "Advance the timeline by 1 frame to step the simulation once.",
        "open_sample_btn": "Open the bundled sample scene to try this deformer.",
        "sel_goal": "Select the connected goal/reference mesh in Object Mode.",
        "sel_target": "Select the deformed target mesh in Object Mode.",
        "select": "Select this deformer node in Maya.",
        "reset": "Reset the simulated mesh state back to the initial shape.",
        "snapshot": "Duplicate the current deformed target mesh without construction history.",
        "delete": "Delete this deformer node from the scene.",
        "envelope": "Global blend weight of the deformer (0 = rest pose, 1 = full deformation).",
        "active": "Enable iterative updates as the timeline advances.",
        "delta": "Time step size per timeline frame.",
        "stepSize": "Maximum allowed per-step displacement clamp / substep control (0 = auto).",
        "shapeMatching": "Strength of the shape-matching term pulling toward the goal mesh.",
        "stiffness": "Elastic restoration stiffness toward the goal mesh.",
        "attenuation": "Velocity damping factor applied each step.",
    },
    "ja": {
        "refresh": "シーン内の shapeFlow / shapeMatching ノード一覧を更新します。",
        "lang_btn": "UI 表示言語を英語 / 日本語で切り替えます。",
        "help_btn": "詳しい使い方とパラメータ解説ウィンドウを開きます。",
        "create_flow": "shapeFlow ノードを作成します（目標メッシュ → 対象メッシュの順に選択）。",
        "create_match": "shapeMatching ノードを作成します（目標メッシュ → 対象メッシュの順に選択）。",
        "play": "シミュレーションを進めるためタイムラインの再生 / 停止を切り替えます。",
        "rewind_reset": "再生を停止して開始フレームへ巻き戻し、全ノードを初期形状にリセットします。",
        "step_fwd": "タイムラインを 1 フレーム進めて 1 ステップだけ更新します。",
        "open_sample_btn": "同梱のサンプルシーンを開きます。",
        "sel_goal": "接続されている目標（参照）メッシュをオブジェクトモードで選択します。",
        "sel_target": "変形対象メッシュをオブジェクトモードで選択します。",
        "select": "このデフォーマノードを選択します。",
        "reset": "シミュレーション状態を初期形状にリセットします。",
        "snapshot": "現在の変形結果をヒストリなしのメッシュとして複製保存します。",
        "delete": "このデフォーマノードをシーンから削除します。",
        "envelope": "デフォーマ全体の適用率（0 = 変形なし、1 = 最大変形）。",
        "active": "タイムライン進行に合わせて反復更新を有効にします。",
        "delta": "1 フレームあたりの時間刻み幅。",
        "stepSize": "1 ステップあたりの最大移動量・サブステップ制御（0 = 自動）。",
        "shapeMatching": "目標形状へ引き寄せる shape matching 項の強さ。",
        "stiffness": "目標形状へ戻る弾性の強さ。",
        "attenuation": "各ステップで適用する速度の減衰係数。",
    },
}

_LBL = {
    "en": {
        "envelope": "Envelope",
        "active": "Active",
        "delta": "Delta",
        "stepSize": "Step Size",
        "shapeMatching": "Shape Matching",
        "stiffness": "Stiffness",
        "attenuation": "Attenuation",
    },
    "ja": {
        "envelope": "エンベロープ",
        "active": "有効 (Active)",
        "delta": "時間刻み (Delta)",
        "stepSize": "ステップ幅 (Step Size)",
        "shapeMatching": "形状一致の強さ",
        "stiffness": "剛性 (Stiffness)",
        "attenuation": "減衰 (Attenuation)",
    },
}


def _script_dir():
    try:
        return os.path.dirname(os.path.abspath(__file__))
    except Exception:
        return ""


def _maya_version():
    try:
        return str(cmds.about(version=True)).split()[0]
    except Exception:
        return ""


def _add_local_plugin_paths():
    base = _script_dir()
    if not base:
        return []
    root = os.path.dirname(base) if os.path.basename(base).lower() == str("scripts") else base
    ver = _maya_version()
    candidates = [os.path.join(root, str("plug-ins"), str(ver))] if ver else []
    candidates += [os.path.join(root, str("plug-ins")), root]
    existing = [p for p in candidates if os.path.isdir(p)]
    env_key = str("MAYA_PLUG_IN_PATH")
    parts = [p for p in os.environ.get(env_key, str("")).split(os.pathsep) if p]
    changed = False
    for p in existing:
        if p not in parts:
            parts.insert(0, p)
            changed = True
    if changed:
        os.environ[env_key] = os.pathsep.join(parts)
    return existing


def _get_lang():
    if cmds.optionVar(exists=OPT_LANG):
        val = cmds.optionVar(query=OPT_LANG)
        if val in _TEXT:
            return val
    try:
        if str(cmds.about(uiLanguage=True)).lower().startswith("ja"):
            return "ja"
    except Exception:
        pass
    return "en"


def _ensure_plugin_loaded(plugin_name, quiet=False):
    variants = [plugin_name]
    if plugin_name and plugin_name[0].islower():
        variants.append(plugin_name[0].upper() + plugin_name[1:])
    for v in variants:
        try:
            if cmds.pluginInfo(v, query=True, loaded=True):
                return True
        except Exception:
            pass
    paths = _add_local_plugin_paths()
    for v in variants:
        try:
            cmds.loadPlugin(v, quiet=True)
            return True
        except Exception:
            pass
    for d in paths:
        for v in variants:
            for ext in (".mll", ".bundle", ".so"):
                fp = os.path.join(d, str(v + ext))
                if os.path.isfile(fp):
                    try:
                        cmds.loadPlugin(fp, quiet=True)
                        return True
                    except Exception:
                        pass
    if not quiet:
        cmds.warning(_TEXT[_get_lang()]["warn_missing"].format(plugin_name, _maya_version()))
    return False


def _notify(msg):
    try:
        if not cmds.about(batch=True):
            cmds.inViewMessage(amg=msg, pos="topCenter", fade=True, fadeStayTime=1800)
    except Exception:
        pass
    print(msg)


def _get_mesh_shape(node):
    if not node or not cmds.objExists(node):
        return None
    if cmds.nodeType(node) == "mesh":
        return node
    shapes = cmds.listRelatives(node, shapes=True, noIntermediate=True, type="mesh", fullPath=True) or []
    return shapes[0] if shapes else None


def _safe_attr_ctrl(node, attr, label, ann=""):
    plug = "{0}.{1}".format(node, attr)
    if cmds.objExists(plug):
        if ann:
            cmds.attrControlGrp(label=label, attribute=plug, annotation=ann)
        else:
            cmds.attrControlGrp(label=label, attribute=plug)


def _set_if_free(plug, value):
    if not cmds.objExists(plug):
        return False
    try:
        if not cmds.getAttr(plug, settable=True):
            return False
        cmds.setAttr(plug, value)
        return True
    except Exception:
        return False


def _safe_slider(node, attr, label, mn, mx, ann="", field_min=None, field_max=None):
    plug = "{0}.{1}".format(node, attr)
    if cmds.objExists(plug):
        cur = None
        try:
            cur = float(cmds.getAttr(plug))
        except Exception:
            cur = None
        fmn = mn if field_min is None else field_min
        fmx = max(mx * 10.0, 100.0) if field_max is None else field_max
        slider_max = max(float(mx), float(cur) * 1.5) if (cur is not None and cur > mx) else mx
        kw = {
            "label": label,
            "attribute": plug,
            "minValue": mn,
            "maxValue": slider_max,
            "fieldMinValue": fmn,
            "fieldMaxValue": fmx,
            "columnWidth3": (165, 65, 155),
        }
        if ann:
            kw["annotation"] = ann
        cmds.attrFieldSliderGrp(**kw)


class UI_ShapeFlow(object):
    uiID = "ShapeFlow"
    title = "ShapeFlowPlugin"

    def __init__(self):
        self.lang = _get_lang()
        self._childLayout = None
        self._how_collapsed = False
        self._sel_status_ctrl = None
        self._refresh_pending = False
        self._lang_pending = False
        self._collapsed_cards = {}
        self._cards = {}
        self._saved_playback_speed = None
        for dtype in DEFORMER_TYPES:
            _ensure_plugin_loaded(dtype, quiet=True)
        if not cmds.about(batch=True):
            self._build_window()

    def _require_node(self, node):
        if node and cmds.objExists(node):
            return True
        self.updateUI()
        return False

    def _resolve_create_selection(self):
        sel = cmds.ls(selection=True, type="transform", long=True) or []
        meshes = [t for t in sel if _get_mesh_shape(t)]
        if not meshes:
            return None, None, "none"
        if len(meshes) == 1:
            return None, meshes[0], "target_only"
        return meshes[-2], meshes[-1], "ready"

    def _restore_playback_speed(self):
        if self._saved_playback_speed is not None:
            try:
                cmds.playbackOptions(playbackSpeed=self._saved_playback_speed)
            except Exception:
                pass
            self._saved_playback_speed = None

    def _tr(self, key):
        return _TEXT[self.lang][key]

    def _ann(self, key):
        return _ANN[self.lang][key]

    def _lbl(self, key):
        return _LBL[self.lang][key]

    def getHelpText(self):
        return self._tr("help_detail")

    def showHelp(self):
        text = self.getHelpText()
        if cmds.about(batch=True):
            return text
        help_id = self.uiID + "HelpWin"
        if cmds.window(help_id, exists=True):
            cmds.deleteUI(help_id)
        win = cmds.window(help_id, title=self._tr("help_win_title"), widthHeight=(560, 460), sizeable=True)
        form = cmds.formLayout(numberOfDivisions=100)
        sf = cmds.scrollField(editable=False, wordWrap=True, text=text)
        btn = cmds.button(
            label=self._tr("close"),
            height=26,
            command=lambda _x, wid=help_id: cmds.deleteUI(wid) if cmds.window(wid, exists=True) else None,
        )
        cmds.formLayout(
            form,
            edit=True,
            attachForm=[
                (sf, "top", 6), (sf, "left", 6), (sf, "right", 6),
                (btn, "left", 6), (btn, "right", 6), (btn, "bottom", 6),
            ],
            attachControl=[(sf, "bottom", 6, btn)],
        )
        cmds.showWindow(win)
        return text

    def _build_window(self):
        if cmds.window(self.uiID, exists=True):
            cmds.deleteUI(self.uiID)
        win = cmds.window(
            self.uiID,
            title=self._tr("title"),
            menuBar=True,
            widthHeight=(460, 500),
            sizeable=True,
            closeCommand=lambda *args: self._restore_playback_speed(),
        )
        cmds.menu(label=self._tr("menu_create"), tearOff=True)
        for dtype in DEFORMER_TYPES:
            ann_key = "create_flow" if dtype == "shapeFlow" else "create_match"
            cmds.menuItem(label=dtype, annotation=self._ann(ann_key), command=lambda _x, dt=dtype: self.initPlugin(dt))
        self._build_samples_menu()
        cmds.menu(label=self._tr("menu_help"), helpMenu=True, tearOff=True)
        cmds.menuItem(label=self._tr("menu_help_guide"), annotation=self._ann("help_btn"), command=lambda _x: self.showHelp())

        self._root = cmds.formLayout(numberOfDivisions=100)
        self._header = cmds.columnLayout(adjustableColumn=True, rowSpacing=4)

        cmds.rowLayout(numberOfColumns=4, adjustableColumn=1, columnAttach=[(1, "both", 2), (2, "both", 2), (3, "both", 2), (4, "both", 2)])
        cmds.text(label="<b>ShapeFlow / ShapeMatching</b>  (Maya 2014–2027)", align="left")
        cmds.button(label=self._tr("refresh"), width=72, annotation=self._ann("refresh"), command=lambda _x: self.updateUI())
        cmds.button(label=self._tr("lang_btn"), width=64, annotation=self._ann("lang_btn"), command=lambda _x: self._toggle_lang())
        cmds.button(label="?", width=28, annotation=self._ann("help_btn"), command=lambda _x: self.showHelp())
        cmds.setParent("..")

        cmds.frameLayout(
            label=self._tr("how_title"),
            collapsable=True,
            collapse=self._how_collapsed,
            collapseCommand=lambda: setattr(self, "_how_collapsed", True),
            expandCommand=lambda: setattr(self, "_how_collapsed", False),
            marginWidth=6,
            marginHeight=4,
        )
        cmds.text(label=self._tr("how_body"), align="left")
        cmds.setParent("..")

        self._sel_status_ctrl = cmds.text(label="", align="left")
        self.updateSelectionStatus()

        cmds.rowLayout(numberOfColumns=2, columnWidth2=(215, 215))
        cmds.button(
            label=self._tr("create_flow"),
            height=28,
            backgroundColor=(0.24, 0.42, 0.56),
            annotation=self._ann("create_flow"),
            command=lambda _x: self.initPlugin("shapeFlow"),
        )
        cmds.button(
            label=self._tr("create_match"),
            height=28,
            backgroundColor=(0.28, 0.48, 0.40),
            annotation=self._ann("create_match"),
            command=lambda _x: self.initPlugin("shapeMatching"),
        )
        cmds.setParent("..")

        cmds.rowLayout(numberOfColumns=3, columnWidth3=(155, 155, 120))
        cmds.button(label=self._tr("rewind_reset"), annotation=self._ann("rewind_reset"), command=lambda _x: self.rewindAndReset())
        cmds.button(label=self._tr("play"), annotation=self._ann("play"), command=lambda _x: self._toggle_play())
        cmds.button(label=self._tr("step_fwd"), annotation=self._ann("step_fwd"), command=lambda _x: self.stepForward())
        cmds.setParent("..")

        cmds.separator(style="in", height=8)
        cmds.setParent(self._root)

        self._scroll = cmds.scrollLayout(childResizable=True, horizontalScrollBarThickness=0)
        self._parentLayout = cmds.columnLayout(adjustableColumn=True, rowSpacing=6)
        self.createUISet()

        cmds.formLayout(
            self._root,
            edit=True,
            attachForm=[
                (self._header, "top", 6), (self._header, "left", 6), (self._header, "right", 6),
                (self._scroll, "left", 4), (self._scroll, "right", 4), (self._scroll, "bottom", 6),
            ],
            attachControl=[(self._scroll, "top", 4, self._header)],
        )
        if not cmds.about(batch=True):
            for ev, cb in (
                ("SelectionChanged", lambda: self._on_selection_changed()),
                ("SceneOpened", lambda: self._on_scene_changed()),
                ("NewSceneOpened", lambda: self._on_scene_changed()),
                ("Undo", lambda: self.updateUI()),
                ("Redo", lambda: self.updateUI()),
                ("NameChanged", lambda: self.updateUI()),
            ):
                try:
                    cmds.scriptJob(event=[ev, cb], parent=win, protected=True)
                except Exception:
                    pass
        cmds.showWindow(win)

    def _on_selection_changed(self):
        self.updateSelectionStatus()
        self._sync_cards()

    def _sync_cards(self):
        if cmds.about(batch=True) or not self._cards:
            return
        types = set(DEFORMER_TYPES)
        active = set()
        for s in (cmds.ls(selection=True, long=True, objectsOnly=True) or []):
            try:
                near = (cmds.listHistory(s, pruneDagObjects=True) or []) + (cmds.listHistory(s, future=True, pruneDagObjects=True) or [])
            except Exception:
                near = []
            for h in near:
                if cmds.objExists(h) and cmds.nodeType(h) in types:
                    active.add(h)
        if active:
            for node, frame in self._cards.items():
                if cmds.frameLayout(frame, exists=True):
                    col = node not in active
                    cmds.frameLayout(frame, edit=True, collapse=col)
                    self._collapsed_cards[node] = col

    def _on_scene_changed(self):
        self.updateSelectionStatus()
        self.updateUI()

    def updateSelectionStatus(self):
        goal, target, state = self._resolve_create_selection()
        if state == "none":
            msg = self._tr("sel_none")
        elif state == "target_only":
            msg = self._tr("sel_one").format(target.rsplit("|", 1)[-1])
        else:
            g_sh = _get_mesh_shape(goal)
            t_sh = _get_mesh_shape(target)
            gv = cmds.polyEvaluate(g_sh, vertex=True) if g_sh else 0
            tv = cmds.polyEvaluate(t_sh, vertex=True) if t_sh else 0
            g_lbl = goal.rsplit("|", 1)[-1]
            t_lbl = target.rsplit("|", 1)[-1]
            if gv == tv and gv > 0:
                msg = self._tr("sel_ready").format(g_lbl, t_lbl, gv)
            else:
                msg = self._tr("sel_mismatch").format(g_lbl, gv, t_lbl, tv)
        if not cmds.about(batch=True) and self._sel_status_ctrl:
            try:
                if cmds.text(self._sel_status_ctrl, exists=True):
                    cmds.text(self._sel_status_ctrl, edit=True, label=msg)
            except Exception:
                pass
        return msg

    def _has_samples(self):
        ex_dir = self._examples_dir()
        if not ex_dir or not os.path.isdir(ex_dir):
            return False
        return any(f.lower().endswith(".ma") for f in os.listdir(ex_dir))

    def _toggle_lang(self):
        self.lang = "ja" if self.lang == "en" else "en"
        cmds.optionVar(stringValue=(OPT_LANG, self.lang))
        if cmds.about(batch=True) or getattr(self, "_lang_pending", False):
            return
        self._lang_pending = True
        cmds.evalDeferred(self._rebuild_lang_now, lowestPriority=True)

    def _rebuild_lang_now(self):
        self._lang_pending = False
        self._build_window()
        if cmds.window(self.uiID + "HelpWin", exists=True):
            self.showHelp()

    def _examples_dir(self):
        try:
            return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), str("examples"))
        except Exception:
            return ""

    def _build_samples_menu(self):
        ex_dir = self._examples_dir()
        if not ex_dir or not os.path.isdir(ex_dir):
            return
        files = sorted(f for f in os.listdir(ex_dir) if f.lower().endswith(".ma"))
        if not files:
            return
        cmds.menu(label=self._tr("menu_samples"), tearOff=True)
        for fname in files:
            cmds.menuItem(label=fname, command=lambda _x, fn=fname: self.loadSampleScene(fn))
        cmds.menuItem(divider=True)
        cmds.menuItem(label=self._tr("menu_unkey_sample"), command=lambda _x: self.releaseSampleKeys())

    def releaseSampleKeys(self):
        targets = []
        seen = set()
        for dt in DEFORMER_TYPES:
            if cmds.pluginInfo(dt, query=True, loaded=True):
                for n in (cmds.ls(type=dt) or []):
                    goal = self._get_goal_transform(n)
                    if goal and goal not in seen:
                        seen.add(goal)
                        targets.append(goal)
        if not targets:
            return 0
        t0 = cmds.playbackOptions(query=True, minTime=True)
        cmds.undoInfo(openChunk=True)
        try:
            cmds.currentTime(t0)
            cmds.cutKey(targets, clear=True)
            cmds.select(targets[0], replace=True)
        finally:
            cmds.undoInfo(closeChunk=True)
        _notify(self._tr("msg_keys_released").format(len(targets), t0))
        return len(targets)

    def loadSampleScene(self, filename=None, force=False):
        ex_dir = self._examples_dir()
        if not ex_dir or not os.path.isdir(ex_dir):
            cmds.warning(self._tr("warn_no_sample").format(filename or "examples/"))
            return None
        if filename is None:
            files = sorted(f for f in os.listdir(ex_dir) if f.lower().endswith(".ma"))
            if not files:
                cmds.warning(self._tr("warn_no_sample").format("*.ma"))
                return None
            filename = files[0]
        sample_path = os.path.join(ex_dir, str(filename))
        if not os.path.isfile(sample_path):
            cmds.warning(self._tr("warn_no_sample").format(sample_path))
            return None
        for dtype in DEFORMER_TYPES:
            _ensure_plugin_loaded(dtype, quiet=True)
        if not force and not cmds.about(batch=True) and cmds.file(query=True, modified=True):
            res = cmds.confirmDialog(
                title=self._tr("title"),
                message=self._tr("confirm_sample").format(filename),
                button=["OK", "Cancel"],
                defaultButton="OK",
                cancelButton="Cancel",
                dismissString="Cancel",
            )
            if res != "OK":
                return None
        cmds.file(sample_path, open=True, force=True)
        if cmds.window(self.uiID, exists=True):
            self.updateUI()
        return sample_path

    def _toggle_play(self):
        if cmds.play(query=True, state=True):
            cmds.play(state=False)
            self._restore_playback_speed()
        else:
            if self._saved_playback_speed is None:
                try:
                    self._saved_playback_speed = cmds.playbackOptions(query=True, playbackSpeed=True)
                except Exception:
                    self._saved_playback_speed = None
            try:
                cmds.playbackOptions(playbackSpeed=0)
            except Exception:
                pass
            cmds.play(forward=True)

    def rewindAndReset(self):
        try:
            if cmds.play(query=True, state=True):
                cmds.play(state=False)
        except Exception:
            pass
        self._restore_playback_speed()
        try:
            start_t = cmds.playbackOptions(query=True, minTime=True)
            cmds.currentTime(start_t)
        except Exception:
            pass
        for dtype in DEFORMER_TYPES:
            try:
                if cmds.pluginInfo(dtype, query=True, loaded=True):
                    for n in (cmds.ls(type=dtype) or []):
                        self.resetNode(n)
            except Exception:
                pass

    def stepForward(self):
        cur_t = cmds.currentTime(query=True)
        cmds.currentTime(cur_t + 1.0)
        return cur_t + 1.0

    def _get_goal_transform(self, node):
        if not node or not cmds.objExists(node):
            return None
        conns = cmds.listConnections(node + ".startShape", source=True, destination=False, shapes=True) or []
        if not conns:
            return None
        if cmds.nodeType(conns[0]) == "mesh":
            parents = cmds.listRelatives(conns[0], parent=True, fullPath=True) or []
            return parents[0] if parents else conns[0]
        return (cmds.ls(conns[0], long=True) or [conns[0]])[0]

    def _get_target_transform(self, node):
        if not node or not cmds.objExists(node):
            return None
        geoms = cmds.deformer(node, query=True, geometry=True) or []
        if not geoms:
            return None
        if cmds.nodeType(geoms[0]) == "transform":
            return (cmds.ls(geoms[0], long=True) or [geoms[0]])[0]
        parents = cmds.listRelatives(geoms[0], parent=True, fullPath=True) or []
        return parents[0] if parents else geoms[0]

    def createUISet(self):
        self._cards = {}
        cmds.setParent(self._parentLayout)
        self._childLayout = cmds.columnLayout(adjustableColumn=True, rowSpacing=6)
        found = 0
        for dtype in DEFORMER_TYPES:
            if not cmds.pluginInfo(dtype, query=True, loaded=True):
                continue
            for node in cmds.ls(type=dtype) or []:
                found += 1
                self._build_node_card(node, dtype)
        if found == 0:
            cmds.text(label=self._tr("empty"), align="center", height=40)
            if self._has_samples():
                cmds.button(label=self._tr("open_sample_btn"), height=26, annotation=self._ann("open_sample_btn"), command=lambda _x: self.loadSampleScene())

    def _build_node_card(self, node, dtype):
        cmds.setParent(self._childLayout)
        is_col = self._collapsed_cards.get(node, False)
        card = cmds.frameLayout(
            label="{0}  [{1}]".format(node, dtype),
            collapsable=True,
            collapse=is_col,
            collapseCommand=lambda n=node: self._collapsed_cards.__setitem__(n, True),
            expandCommand=lambda n=node: self._collapsed_cards.__setitem__(n, False),
            marginWidth=6,
            marginHeight=6,
        )
        self._cards[node] = card
        cmds.columnLayout(adjustableColumn=True, rowSpacing=3)
        goal_tr = self._get_goal_transform(node)
        tgt_tr = self._get_target_transform(node)
        goal_lbl = goal_tr.rsplit("|", 1)[-1] if goal_tr else "-"
        tgt_lbl = tgt_tr.rsplit("|", 1)[-1] if tgt_tr else "-"
        cmds.text(label=self._tr("card_conn").format(goal_lbl, tgt_lbl), align="left")
        cmds.rowLayout(numberOfColumns=5, columnWidth5=(105, 76, 62, 76, 66))
        cmds.button(label=self._tr("sel_goal"), backgroundColor=(0.22, 0.48, 0.42), annotation=self._ann("sel_goal"), command=lambda _x, n=node: self.selectGoalMesh(n) if self._require_node(n) else None)
        cmds.button(label=self._tr("sel_target"), annotation=self._ann("sel_target"), command=lambda _x, n=node: self.selectTargetMesh(n) if self._require_node(n) else None)
        cmds.button(label=self._tr("select"), annotation=self._ann("select"), command=lambda _x, n=node: cmds.select(n, replace=True) if self._require_node(n) else None)
        cmds.button(label=self._tr("reset"), annotation=self._ann("reset"), command=lambda _x, n=node: self.resetNode(n))
        cmds.button(label=self._tr("delete"), backgroundColor=(0.52, 0.24, 0.24), annotation=self._ann("delete"), command=lambda _x, n=node: self.deleteNode(n))
        cmds.setParent("..")

        cmds.button(label=self._tr("snapshot"), height=22, annotation=self._ann("snapshot"), command=lambda _x, n=node: self.snapshotResult(n))

        _safe_attr_ctrl(node, "envelope", self._lbl("envelope"), self._ann("envelope"))
        _safe_attr_ctrl(node, "active", self._lbl("active"), self._ann("active"))
        _safe_slider(node, "delta", self._lbl("delta"), 0.001, 2.0, self._ann("delta"), field_min=0.0, field_max=100.0)
        _safe_slider(node, "stepSize", self._lbl("stepSize"), 0.0, 2.0, self._ann("stepSize"), field_min=0.0, field_max=100.0)
        if dtype == "shapeFlow":
            _safe_slider(node, "shapeMatching", self._lbl("shapeMatching"), 0.0, 20.0, self._ann("shapeMatching"), field_min=0.0, field_max=1000.0)
        else:
            _safe_slider(node, "stiffness", self._lbl("stiffness"), 0.0, 20.0, self._ann("stiffness"), field_min=0.0, field_max=1000.0)
            _safe_slider(node, "attenuation", self._lbl("attenuation"), 0.0, 1.0, self._ann("attenuation"), field_min=0.0, field_max=1.0)
        cmds.setParent(self._childLayout)

    def snapshotResult(self, node):
        if not self._require_node(node):
            return []
        geoms = cmds.deformer(node, query=True, geometry=True) or []
        meshes = []
        seen = set()
        for g in geoms:
            tr = (cmds.ls(g, long=True) or [g])[0] if cmds.nodeType(g) == "transform" else ((cmds.listRelatives(g, parent=True, fullPath=True) or [g])[0])
            if tr and tr not in seen and _get_mesh_shape(tr):
                seen.add(tr)
                meshes.append(tr)
        if not meshes:
            cmds.warning(self._tr("warn_no_target_snap").format(node))
            return []
        dups = []
        cmds.undoInfo(openChunk=True)
        try:
            for tr in meshes:
                short = tr.rsplit("|", 1)[-1].replace(":", "_")
                dup = cmds.duplicate(tr, name="{0}_snapshot1".format(short))[0]
                for sh in (cmds.listRelatives(dup, shapes=True, fullPath=True) or []):
                    try:
                        if cmds.getAttr(sh + ".intermediateObject"):
                            cmds.delete(sh)
                    except Exception:
                        pass
                dups.append(dup)
            if dups:
                cmds.select(dups, replace=True)
                _notify(self._tr("msg_snapshot").format(", ".join(d.rsplit("|", 1)[-1] for d in dups)))
            return dups
        finally:
            cmds.undoInfo(closeChunk=True)

    def selectGoalMesh(self, node):
        goal_tr = self._get_goal_transform(node)
        if not goal_tr:
            cmds.warning(self._tr("warn_no_goal").format(node))
            return None
        cmds.selectMode(object=True)
        cmds.select(goal_tr, replace=True)
        _notify(self._tr("msg_sel_goal").format(goal_tr.rsplit("|", 1)[-1]))
        return goal_tr

    def selectTargetMesh(self, node):
        tgt_tr = self._get_target_transform(node)
        if not tgt_tr:
            cmds.warning(self._tr("warn_no_target").format(node))
            return None
        cmds.selectMode(object=True)
        cmds.select(tgt_tr, replace=True)
        _notify(self._tr("msg_sel_target").format(tgt_tr.rsplit("|", 1)[-1]))
        return tgt_tr

    def initPlugin(self, deformerType):
        if not _ensure_plugin_loaded(deformerType):
            return None
        goal, target, state = self._resolve_create_selection()
        if state != "ready":
            cmds.warning(self._tr("warn_sel"))
            return None
        goal_shape = _get_mesh_shape(goal)
        tgt_shape = _get_mesh_shape(target)
        if not goal_shape or not tgt_shape:
            cmds.warning(self._tr("warn_sel"))
            return None
        gv = cmds.polyEvaluate(goal_shape, vertex=True)
        tv = cmds.polyEvaluate(tgt_shape, vertex=True)
        if gv != tv:
            cmds.warning(self._tr("warn_vcount_mismatch").format(gv, tv))
            return None
        cmds.undoInfo(openChunk=True)
        try:
            cmds.select(target, replace=True)
            deformer = cmds.deformer(type=deformerType)[0]
            cmds.connectAttr(goal_shape + ".outMesh", deformer + ".startShape", force=True)
            if cmds.objExists("time1.outTime"):
                cmds.connectAttr("time1.outTime", deformer + ".slider", force=True)
            _set_if_free(deformer + ".active", True)
            if deformerType == "shapeMatching":
                _set_if_free(deformer + ".delta", 0.08)
                _set_if_free(deformer + ".stiffness", 1.0)
                _set_if_free(deformer + ".attenuation", 0.85)
            _notify(self._tr("msg_created").format(deformerType, deformer))
            self.updateUI()
            return deformer
        finally:
            cmds.undoInfo(closeChunk=True)

    def resetNode(self, node):
        if not self._require_node(node):
            return
        cmds.undoInfo(openChunk=True)
        try:
            if cmds.objExists(node + ".reset"):
                plug = node + ".reset"
                cmds.setAttr(plug, int(cmds.getAttr(plug)) + 1)
                cmds.dgdirty(node)
        finally:
            cmds.undoInfo(closeChunk=True)

    def deleteNode(self, node):
        if cmds.objExists(node):
            cmds.undoInfo(openChunk=True)
            try:
                cmds.delete(node)
            finally:
                cmds.undoInfo(closeChunk=True)
        self.updateUI()

    def updateUI(self):
        if cmds.about(batch=True) or not self._childLayout:
            return
        if getattr(self, "_refresh_pending", False):
            return
        self._refresh_pending = True
        cmds.evalDeferred(self._do_update_ui, lowestPriority=True)

    def _do_update_ui(self):
        self._refresh_pending = False
        if cmds.about(batch=True) or not self._childLayout:
            return
        if cmds.columnLayout(self._childLayout, exists=True):
            cmds.deleteUI(self._childLayout)
        self.createUISet()


def show():
    return UI_ShapeFlow()
