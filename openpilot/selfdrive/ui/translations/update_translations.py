#!/usr/bin/env python3
import ast
from itertools import chain
import json
import os
import re
from openpilot.common.basedir import BASEDIR
from openpilot.system.ui.lib.multilang import SYSTEM_UI_DIR, TRANSLATIONS_DIR, UI_DIR, multilang
from openpilot.selfdrive.ui.translations.potools import POEntry, extract_strings, generate_pot, merge_po, init_po

LANGUAGES_FILE = os.path.join(str(TRANSLATIONS_DIR), "languages.json")
POT_FILE = os.path.join(str(TRANSLATIONS_DIR), "app.pot")
# TOP: alert texts the UI shows with tr()
OFFROAD_ALERTS_FILE = os.path.join("openpilot", "selfdrive", "selfdrived", "alerts_offroad.json")
EVENTS_FILE = os.path.join("openpilot", "selfdrive", "selfdrived", "events.py")
# TOP: the fleet manager's pages, in the phone's language: tr() in its .py files and {{ tr("...") }} in its templates
FLEETMANAGER_DIR = os.path.join("openpilot", "system", "fleetmanager")
TEMPLATE_TR_RE = re.compile(r'tr\("((?:[^"\\]|\\.)*)"\)')


def alert_texts() -> list[tuple[str, str]]:
  """(text, file) of the offroad alerts and of the onroad alerts' literal text1/text2 in events.py"""
  texts = []
  with open(os.path.join(BASEDIR, OFFROAD_ALERTS_FILE), encoding='utf-8') as f:
    texts += [(alert.get("text", ""), OFFROAD_ALERTS_FILE) for alert in json.load(f).values()]

  with open(os.path.join(BASEDIR, EVENTS_FILE), encoding='utf-8') as f:
    tree = ast.parse(f.read())
  for node in ast.walk(tree):
    if not isinstance(node, ast.Call):
      continue
    name = node.func.id if isinstance(node.func, ast.Name) else node.func.attr if isinstance(node.func, ast.Attribute) else ""
    if name.endswith("Alert"):
      texts += [(arg.value, EVENTS_FILE) for arg in node.args[:2] if isinstance(arg, ast.Constant) and isinstance(arg.value, str)]

  # already-Chinese TOP texts need no translation
  return [(text, file) for text, file in texts if text.strip() and text.isascii()]


def template_texts() -> list[tuple[str, str]]:
  """(text, file) of {{ tr("...") }} in the fleet manager's templates"""
  texts = []
  templates = os.path.join(FLEETMANAGER_DIR, "templates")
  for name in sorted(os.listdir(os.path.join(BASEDIR, templates))):
    if name.endswith(".html"):
      with open(os.path.join(BASEDIR, templates, name), encoding="utf-8") as f:
        # the string literal's escapes, without turning UTF-8 text into Latin-1 (unicode_escape would)
        texts += [(ast.literal_eval(f'"{text}"'), os.path.join(templates, name)) for text in TEMPLATE_TR_RE.findall(f.read())]
  return texts


def add_alert_texts(entries: list[POEntry]) -> None:
  seen = {e.msgid: e for e in entries}
  for text, file in alert_texts() + template_texts():
    if text not in seen:
      seen[text] = POEntry(msgid=text)
      entries.append(seen[text])
    if f"{file}:1" not in seen[text].source_refs:
      seen[text].source_refs.append(f"{file}:1")


def update_translations():
  files = []
  for root, _, filenames in chain(os.walk(SYSTEM_UI_DIR),
                                  os.walk(os.path.join(str(UI_DIR), "widgets")),
                                  os.walk(os.path.join(str(UI_DIR), "layouts")),
                                  os.walk(os.path.join(str(UI_DIR), "onroad")),
                                  os.walk(os.path.join(str(UI_DIR), "mici")),  # TOP: C4's UI
                                  os.walk(os.path.join(BASEDIR, "top", "system", "opview_api")),  # TOP: opview app API
                                  os.walk(os.path.join(BASEDIR, FLEETMANAGER_DIR))):  # TOP: the fleet manager
    if os.sep + "tests" in root:
      continue
    for filename in filenames:
      if filename.endswith(".py"):
        files.append(os.path.relpath(os.path.join(root, filename), BASEDIR))

  # Extract translatable strings and generate .pot template
  entries = extract_strings(files, BASEDIR)
  add_alert_texts(entries)
  generate_pot(entries, POT_FILE)

  # Generate/update translation files for each language
  for name in multilang.languages.values():
    po_file = os.path.join(str(TRANSLATIONS_DIR), f"app_{name}.po")
    if os.path.exists(po_file):
      merge_po(po_file, POT_FILE)
    else:
      init_po(POT_FILE, po_file, name)


if __name__ == "__main__":
  update_translations()
