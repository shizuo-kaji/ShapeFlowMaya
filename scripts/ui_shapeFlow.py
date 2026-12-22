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
            "1. Select the goal/reference mesh first (same vertex count).\n"
            "2. Shift-select the target mesh to deform last.\n"
            "3. Click 'Create shapeFlow' or 'Create shapeMatching'.\n"
            "4. Enable 'Active' and press Play on the timeline."
        ),
        "create_flow": "Create shapeFlow",
        "create_match": "Create shapeMatching",
        "play": "Play / Stop",
        "refresh": "Refresh",
        "lang_btn": "日本語",
        "select": "Select",
        "reset": "Reset",
        "delete": "Delete",
        "empty": "No shapeFlow or shapeMatching nodes in the current scene.",
        "warn_sel": "Select the goal mesh first, then Shift-select the target mesh to deform.",
        "warn_missing": "Plugin '{0}' could not be loaded for Maya {1}. Build it with 'python build.py'.",
        "msg_created": "Created {0}: {1}",
        "menu_create": "Plugin",
        "menu_samples": "Samples",
        "confirm_sample": "Open sample scene '{0}'?\nUnsaved changes in the current scene will be lost.",
        "warn_no_sample": "Sample scene not found: {0}",
    },
    "ja": {
        "title": "ShapeFlow / ShapeMatching",
        "how_title": "使い方",
        "how_body": (
            "1. 最初に目標（参照）メッシュを選択します（同頂点数）。\n"
            "2. Shift キーを押しながら変形対象メッシュを選択します。\n"
            "3. 「shapeFlow を作成」または「shapeMatching を作成」を押します。\n"
            "4. 「Active」をオンにし、タイムラインを再生してください。"
        ),
        "create_flow": "shapeFlow を作成",
        "create_match": "shapeMatching を作成",
        "play": "再生 / 停止",
        "refresh": "更新",
        "lang_btn": "EN",
        "select": "選択",
        "reset": "リセット",
        "delete": "削除",
        "empty": "シーン内に shapeFlow / shapeMatching ノードがありません。",
        "warn_sel": "目標メッシュを選択し、最後に変形対象メッシュを Shift+選択してください。",
        "warn_missing": "プラグイン '{0}' を Maya {1} で読み込めませんでした。'python build.py' でビルドしてください。",
        "msg_created": "{0} を作成しました: {1}",
        "menu_create": "Plugin",
        "menu_samples": "サンプル",
        "confirm_sample": "サンプルシーン '{0}' を開きますか？\n現在のシーンの未保存の変更は失われます。",
        "warn_no_sample": "サンプルシーンが見つかりません: {0}",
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


def _safe_attr_ctrl(node, attr, label):
    plug = "{0}.{1}".format(node, attr)
    if cmds.objExists(plug):
        cmds.attrControlGrp(label=label, attribute=plug)


def _safe_slider(node, attr, label, mn, mx):
    plug = "{0}.{1}".format(node, attr)
    if cmds.objExists(plug):
        cmds.attrFieldSliderGrp(
            label=label, attribute=plug, minValue=mn, maxValue=mx, columnWidth3=(155, 65, 160)
        )


class UI_ShapeFlow(object):
    uiID = "ShapeFlow"
    title = "ShapeFlowPlugin"

    def __init__(self):
        self.lang = _get_lang()
        self._childLayout = None
        for dtype in DEFORMER_TYPES:
            _ensure_plugin_loaded(dtype, quiet=True)
        if not cmds.about(batch=True):
            self._build_window()

    def _tr(self, key):
        return _TEXT[self.lang][key]

    def _build_window(self):
        if cmds.window(self.uiID, exists=True):
            cmds.deleteUI(self.uiID)
        win = cmds.window(
            self.uiID,
            title=self._tr("title"),
            menuBar=True,
            widthHeight=(450, 440),
            sizeable=True,
        )
        cmds.menu(label=self._tr("menu_create"), tearOff=True)
        for dtype in DEFORMER_TYPES:
            cmds.menuItem(label=dtype, command=lambda _x, dt=dtype: self.initPlugin(dt))
        self._build_samples_menu()

        self._root = cmds.formLayout(numberOfDivisions=100)
        self._header = cmds.columnLayout(adjustableColumn=True, rowSpacing=4)

        cmds.rowLayout(numberOfColumns=3, adjustableColumn=1)
        cmds.text(label="<b>ShapeFlow / ShapeMatching</b>  (Maya 2014–2027)", align="left")
        cmds.button(label=self._tr("refresh"), width=72, command=lambda _x: self.updateUI())
        cmds.button(label=self._tr("lang_btn"), width=72, command=lambda _x: self._toggle_lang())
        cmds.setParent("..")

        cmds.frameLayout(label=self._tr("how_title"), collapsable=True, collapse=True, marginWidth=6, marginHeight=4)
        cmds.text(label=self._tr("how_body"), align="left")
        cmds.setParent("..")

        cmds.rowLayout(numberOfColumns=2, columnWidth2=(215, 215))
        cmds.button(
            label=self._tr("create_flow"),
            height=28,
            backgroundColor=(0.24, 0.42, 0.56),
            command=lambda _x: self.initPlugin("shapeFlow"),
        )
        cmds.button(
            label=self._tr("create_match"),
            height=28,
            backgroundColor=(0.28, 0.48, 0.40),
            command=lambda _x: self.initPlugin("shapeMatching"),
        )
        cmds.setParent("..")

        cmds.button(label=self._tr("play"), command=lambda _x: self._toggle_play())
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
        cmds.showWindow(win)

    def _toggle_lang(self):
        self.lang = "ja" if self.lang == "en" else "en"
        cmds.optionVar(stringValue=(OPT_LANG, self.lang))
        self._build_window()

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
        else:
            cmds.play(forward=True)

    def createUISet(self):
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

    def _build_node_card(self, node, dtype):
        cmds.setParent(self._childLayout)
        cmds.frameLayout(
            label="{0}  [{1}]".format(node, dtype),
            collapsable=True,
            collapse=False,
            marginWidth=6,
            marginHeight=6,
        )
        cmds.columnLayout(adjustableColumn=True, rowSpacing=3)
        cmds.rowLayout(numberOfColumns=3, columnWidth3=(100, 120, 100))
        cmds.button(label=self._tr("select"), command=lambda _x, n=node: cmds.select(n, replace=True))
        cmds.button(label=self._tr("reset"), command=lambda _x, n=node: self.resetNode(n))
        cmds.button(label=self._tr("delete"), backgroundColor=(0.52, 0.24, 0.24), command=lambda _x, n=node: self.deleteNode(n))
        cmds.setParent("..")

        _safe_attr_ctrl(node, "envelope", "Envelope")
        _safe_attr_ctrl(node, "active", "Active")
        _safe_slider(node, "delta", "Delta", 0.001, 2.0)
        if dtype == "shapeFlow":
            _safe_slider(node, "shapeMatching", "Shape Matching", 0.0, 20.0)
        else:
            _safe_slider(node, "stiffness", "Stiffness", 0.0, 20.0)
            _safe_slider(node, "attenuation", "Attenuation", 0.0, 1.0)
        cmds.setParent(self._childLayout)

    def initPlugin(self, deformerType):
        if not _ensure_plugin_loaded(deformerType):
            return None
        meshes = cmds.ls(selection=True, type="transform") or []
        if len(meshes) < 2:
            cmds.warning(self._tr("warn_sel"))
            return None
        cmds.undoInfo(openChunk=True)
        try:
            cmds.select(meshes[-1], replace=True)
            deformer = cmds.deformer(type=deformerType)[0]
            shape = _get_mesh_shape(meshes[-2])
            if shape:
                cmds.connectAttr(shape + ".outMesh", deformer + ".startShape", force=True)
            if cmds.objExists("time1.outTime"):
                cmds.connectAttr("time1.outTime", deformer + ".slider", force=True)
            _notify(self._tr("msg_created").format(deformerType, deformer))
            self.updateUI()
            return deformer
        finally:
            cmds.undoInfo(closeChunk=True)

    def resetNode(self, node):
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
        if cmds.columnLayout(self._childLayout, exists=True):
            cmds.deleteUI(self._childLayout)
        self.createUISet()


def show():
    return UI_ShapeFlow()
