# -*- coding: utf-8 -*-
"""
Génère / met à jour modelisation/parametres.FCStd (tableur "Params")
à partir de modelisation/parametres.py.

Utilisable :
  - par le pont (exécuté dans la session FreeCAD ouverte : le document est
    mis à jour en place et les pièces liées se recalculent) ;
  - sans interface : freecadcmd scripts/sync_parametres.py
"""
import os
import runpy

import FreeCAD

MODELISATION = r"C:\Users\theoy\Documents\Projets\ROV\modelisation"
SOURCE = os.path.join(MODELISATION, "parametres.py")
CIBLE = os.path.join(MODELISATION, "parametres.FCStd")
DOC_NAME = "parametres"
SHEET_NAME = "Params"


def _document():
    for d in FreeCAD.listDocuments().values():
        if d.FileName and os.path.normcase(d.FileName) == os.path.normcase(CIBLE):
            return d
    if os.path.exists(CIBLE):
        return FreeCAD.openDocument(CIBLE)
    d = FreeCAD.newDocument(DOC_NAME)
    d.saveAs(CIBLE)
    return d


def sync():
    groupes = runpy.run_path(SOURCE)["GROUPES"]
    d = _document()
    sheet = d.getObject(SHEET_NAME)
    if sheet is None:
        sheet = d.addObject("Spreadsheet::Sheet", SHEET_NAME)
        sheet.Label = SHEET_NAME

    # Repart d'une feuille vide : les alias supprimés de parametres.py disparaissent.
    sheet.clearAll()

    sheet.set("A1", "Paramètre")
    sheet.set("B1", "Valeur")
    sheet.set("C1", "Commentaire")
    sheet.setStyle("A1:C1", "bold")
    sheet.setColumnWidth("A", 170)
    sheet.setColumnWidth("B", 120)
    sheet.setColumnWidth("C", 520)

    vus = set()
    row = 2
    for titre, params in groupes:
        row += 1
        sheet.set("A%d" % row, titre)
        sheet.setStyle("A%d" % row, "bold")
        sheet.setBackground("A%d:C%d" % (row, row), (0.85, 0.90, 1.0))
        row += 1
        for alias, valeur, commentaire in params:
            if alias in vus:
                raise ValueError("alias en double : %s" % alias)
            vus.add(alias)
            sheet.set("A%d" % row, alias)
            sheet.set("B%d" % row, valeur)
            sheet.setAlias("B%d" % row, alias)
            sheet.set("C%d" % row, commentaire)
            if "à confirmer" in commentaire:
                sheet.setBackground("B%d" % row, (1.0, 0.93, 0.75))
            row += 1

    d.recompute()
    d.save()

    # Contrôle : chaque alias doit avoir une valeur calculée.
    erreurs = []
    for alias in sorted(vus):
        try:
            v = sheet.get(alias)
            print("  %-18s = %s" % (alias, v))
        except Exception as e:
            erreurs.append("%s : %s" % (alias, e))
    if erreurs:
        raise RuntimeError("Paramètres en erreur :\n" + "\n".join(erreurs))
    print("%d paramètres synchronisés -> %s" % (len(vus), CIBLE))
    return d


sync()
