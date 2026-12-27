# -*- coding: utf-8 -*-
"""
Rouvre tout le projet dans FreeCAD sans rien régénérer ni réenregistrer :
  - parametres.FCStd (tableur Params)
  - les pièces générées (berceau, support caméra, gabarit)
  - un document "ROV_ensemble" (NON enregistré) : pièces + composants + tube + bouchon et traversées

À lancer via le pont : exec(open(chemin, encoding="utf-8").read(), {"__name__": "__main__"})
"""
import math
import os
import runpy
import FreeCAD as App
import FreeCADGui as Gui
import Part

MOD = r"C:\Users\theoy\Documents\Projets\ROV\modelisation"
V = App.Vector


def ouvrir(chemin):
    nom = os.path.splitext(os.path.basename(chemin))[0]
    doc = App.listDocuments().get(nom)
    if doc is None:
        doc = App.openDocument(chemin)
    print("Ouvert : %s" % chemin)
    return doc


ouvrir(os.path.join(MOD, "parametres.FCStd"))
C = runpy.run_path(os.path.join(MOD, "scripts", "berceau_commun.py"))
val = C["val"]
n = C["niveaux"]()

PIECES = [("berceau_arriere", "BerceauArriere"), ("berceau_avant", "BerceauAvant"),
          ("support_camera", "SupportCamera"), ("gabarit_percage_bouchon", "Gabarit")]
formes = {}
for nom_doc, nom_obj in PIECES:
    d = ouvrir(os.path.join(MOD, "pieces", nom_doc + ".FCStd"))
    o = d.getObject(nom_obj)
    if o is not None and nom_doc != "gabarit_percage_bouchon":
        formes[nom_obj] = o.Shape

# vue d'ensemble (pièces + fantômes + tube)
vue, _ = C["vue_controle"](n, formes, C["fantomes"](n), nom_doc="ROV_ensemble")

# bouchon arrière + traversées (mêmes positions que bouchon_traversees.py)
E = val("trav_entraxe_min") + 0.2
Z_BAS = 10.0
Z_HAUT = Z_BAS + math.sqrt(E ** 2 - (E / 2) ** 2)
D, L = val("trav_encombrement_d"), val("trav_longueur_int")
TRAV = [("Capteur", -E / 2, Z_HAUT, val("capteur_longueur_int"), val("capteur_six_pans")),
        ("RJ45", E / 2, Z_HAUT, L, D), ("Lampe", -E, Z_BAS, L, D),
        ("SignauxESC", 0.0, Z_BAS, L, D), ("AlimESC", E, Z_BAS, L, D),
        ("Purge", 0.0, -15.0, 10.0, D)]
ep = val("bouchon_ep")
plaque = Part.makeCylinder(val("bouchon_d") / 2, ep, V(0, -ep, 0), V(0, 1, 0))
for (_, x, z, _, _) in TRAV:
    plaque = plaque.cut(Part.makeCylinder(val("trav_trou_d") / 2, ep + 2, V(x, -ep - 1, z), V(0, 1, 0)))
o = vue.addObject("Part::Feature", "Bouchon")
o.Shape = plaque
o.ViewObject.ShapeColor = (0.75, 0.9, 1.0)
o.ViewObject.Transparency = 50
couleurs = [(0.9, 0.3, 0.3), (0.2, 0.5, 0.9), (0.95, 0.85, 0.2), (0.6, 0.3, 0.8), (0.95, 0.5, 0.1), (0.4, 0.4, 0.4)]
for (nom, x, z, Li, d), col in zip(TRAV, couleurs):
    e = vue.addObject("Part::Feature", "T_" + nom)
    e.Shape = Part.makeCylinder(d / 2, Li, V(x, 0, z), V(0, 1, 0))
    e.ViewObject.ShapeColor = col
vue.recompute()

App.setActiveDocument("ROV_ensemble")
try:
    Gui.getDocument("ROV_ensemble").activeView().viewIsometric()
    Gui.getDocument("ROV_ensemble").activeView().fitAll()
except Exception:
    pass
print("Documents ouverts : %s" % ", ".join(App.listDocuments().keys()))
