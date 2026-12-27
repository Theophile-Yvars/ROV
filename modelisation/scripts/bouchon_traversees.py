# -*- coding: utf-8 -*-
"""
Plan des traversées du bouchon arrière (plaque acrylique) + gabarit de perçage imprimable.

Repère : celui du berceau (axe du tube = Y, y = 0 = face intérieure du bouchon, Z vers le haut).
Le plan des trous est vu DE L'INTÉRIEUR du tube (x vers la droite quand on regarde vers le dôme).
Le motif est symétrique gauche/droite : le gabarit peut être posé d'un côté ou de l'autre,
seule l'attribution des trous change.

Contrôles :
  - chaque traversée (écrou intérieur + corps) reste dans le tube avec 1 mm de marge
  - entraxe minimal entre traversées
  - pas de collision avec le berceau (modules ouverts dans FreeCAD) ni avec la batterie
Produit : pieces/gabarit_percage_bouchon.FCStd + exports/gabarit_percage_bouchon.stl
"""
import math
import os
import runpy

MOD = r"C:\Users\theoy\Documents\Projets\ROV\modelisation"
C = runpy.run_path(os.path.join(MOD, "scripts", "berceau_commun.py"))
val, boite, cyl = C["val"], C["boite"], C["cyl"]
import FreeCAD as App
import Part

V = App.Vector
n = C["niveaux"]()
R_tube = val("bouchon_zone_d") / 2
D_ENC = val("trav_encombrement_d")
L_INT = val("trav_longueur_int")

# rangée basse à z = 10 (câbles au-dessus du plateau), rangée haute en quinconce
E = val("trav_entraxe_min") + 0.2
Z_BAS = 10.0
Z_HAUT = Z_BAS + math.sqrt(E ** 2 - (E / 2) ** 2)
# (nom, x, z, longueur intérieure, diamètre d'encombrement)
TRAVERSEES = [
    ("Capteur pression MS5837", -E / 2, Z_HAUT, val("capteur_longueur_int"), val("capteur_six_pans")),
    ("RJ45 ombilical",           E / 2, Z_HAUT, L_INT, D_ENC),
    ("Lampe",                   -E, Z_BAS, L_INT, D_ENC),
    ("Signaux ESC",              0.0, Z_BAS, L_INT, D_ENC),
    ("Alimentation ESC",         E, Z_BAS, L_INT, D_ENC),
    ("Purge (vent plug)",         0.0, -15.0, 10.0, D_ENC),
]
# goujons du berceau : vis M3 x 30 + rondelle large COLLÉES sur la face intérieure (aucun perçage)
FIX_BERCEAU = [(-val("fix_bouchon_x"), val("fix_bouchon_z")), (val("fix_bouchon_x"), val("fix_bouchon_z"))]

print("Zone utile Ø%.0f | encombrement traversée Ø%.0f | entraxe mini %.0f mm"
      % (2 * R_tube, D_ENC, val("trav_entraxe_min")))
ok = True
envs = {}
for (nom, x, z, L, d) in TRAVERSEES:
    r = math.hypot(x, z)
    marge = R_tube - (r + d / 2)
    etat = "OK" if marge >= 1 else "TROP PRÈS DE LA PAROI"
    ok &= marge >= 1
    print("  %-26s (x=%+6.1f, z=%+6.1f) r=%5.1f  marge paroi %+5.1f mm  %s" % (nom, x, z, r, marge, etat))
    envs[nom] = Part.makeCylinder(d / 2, L, V(x, 0, z), V(0, 1, 0))

for i, a in enumerate(TRAVERSEES):
    for b in TRAVERSEES[i + 1:]:
        dist = math.hypot(a[1] - b[1], a[2] - b[2])
        if dist < val("trav_entraxe_min") - 1e-6:
            ok = False
            print("  ENTRAXE trop faible : %s / %s = %.1f mm" % (a[0], b[0], dist))

# collisions avec le berceau et la batterie
fant = C["fantomes"](n)
obstacles = {"Batterie": fant["Batterie"][0]}
for doc_nom, obj_nom in (("berceau_arriere", "BerceauArriere"), ("berceau_avant", "BerceauAvant")):
    d = App.listDocuments().get(doc_nom)
    if d and d.getObject(obj_nom):
        obstacles[obj_nom] = d.getObject(obj_nom).Shape
for nom, env in envs.items():
    for k, s in obstacles.items():
        v = env.common(s).Volume
        if v > 1e-3:
            ok = False
            print("  COLLISION %s / %s : %.1f mm3" % (nom, k, v))
for (x, z) in FIX_BERCEAU:
    for nom, env in envs.items():
        if env.common(Part.makeCylinder(max(4.0, val("goujon_rondelle_d") / 2), 15, V(x, 0, z), V(0, 1, 0))).Volume > 1e-3:
            ok = False
            print("  COLLISION entretoise berceau (%.0f, %.0f) / %s" % (x, z, nom))
print("VERDICT : %s" % ("PLAN VALIDE" if ok else "À CORRIGER"))

# ---------------------------------------------------------------- gabarit de perçage
# Disque Ø zone utile, 2 mm, posé sur la face intérieure du bouchon et centré sur le cercle
# intérieur du tube (tracé au crayon en posant le tube sur la plaque).
EP_G = 2.0
gab = Part.makeCylinder(R_tube - 0.3, EP_G, V(0, 0, 0), V(0, 0, 1))
gab = gab.cut(Part.makeCylinder(1.5, EP_G + 2, V(0, 0, -1), V(0, 0, 1)))         # centre
for (nom, x, z, L, d) in TRAVERSEES:
    gab = gab.cut(Part.makeCylinder(1.6, EP_G + 2, V(x, z, -1), V(0, 0, 1)))      # avant-trou Ø3.2
    # cercle gravé (0.6 mm) au diamètre final de 10 mm pour vérifier le perçage
    gab = gab.cut(Part.makeCylinder(val("trav_trou_d") / 2, 0.6, V(x, z, EP_G - 0.6), V(0, 0, 1))
                  .cut(Part.makeCylinder(val("trav_trou_d") / 2 - 0.6, 1, V(x, z, EP_G - 0.8), V(0, 0, 1))))
for (x, z) in FIX_BERCEAU:
    gab = gab.cut(Part.makeCylinder(0.75, EP_G + 2, V(x, z, -1), V(0, 0, 1)))     # repère de centre Ø1.5
    rr = val("goujon_rondelle_d") / 2                                              # contour de la rondelle
    gab = gab.cut(Part.makeCylinder(rr, 0.6, V(x, z, EP_G - 0.6), V(0, 0, 1))
                  .cut(Part.makeCylinder(rr - 0.6, 1, V(x, z, EP_G - 0.8), V(0, 0, 1))))
# encoche "HAUT" (z+) pour l'orientation
gab = gab.cut(boite(-2, 2, R_tube - 4, R_tube + 1, -1, EP_G + 1))
# languette de préhension en bas
gab = gab.removeSplitter()
print("Gabarit : disque Ø%.1f x %.0f mm, avant-trous Ø3.2 (traversées), Ø1.5 + cercle gravé (repères de collage des goujons, NE PAS PERCER)"
      % (2 * (R_tube - 0.3), EP_G))
C["enregistrer"]("gabarit_percage_bouchon", "Gabarit", gab)

# ---------------------------------------------------------------- vue de contrôle
vue = App.listDocuments().get("bouchon_vue") or App.newDocument("bouchon_vue")
for o in list(vue.Objects):
    vue.removeObject(o.Name)
plaque = Part.makeCylinder(val("bouchon_d") / 2, val("bouchon_ep"), V(0, -val("bouchon_ep"), 0), V(0, 1, 0))
for (nom, x, z, L, d) in TRAVERSEES:
    plaque = plaque.cut(Part.makeCylinder(val("trav_trou_d") / 2, 50, V(x, -30, z), V(0, 1, 0)))
o = vue.addObject("Part::Feature", "Bouchon")
o.Shape = plaque
o.ViewObject.ShapeColor = (0.75, 0.9, 1.0)
o.ViewObject.Transparency = 50
couleurs = [(0.9, 0.3, 0.3), (0.2, 0.5, 0.9), (0.95, 0.85, 0.2), (0.6, 0.3, 0.8), (0.95, 0.5, 0.1), (0.4, 0.4, 0.4)]
for (nom, *_), col in zip(TRAVERSEES, couleurs):
    e = vue.addObject("Part::Feature", "T_" + nom.split()[0])
    e.Shape = envs[nom]
    e.ViewObject.ShapeColor = col
for k, s in obstacles.items():
    e = vue.addObject("Part::Feature", k)
    e.Shape = s
    e.ViewObject.ShapeColor = (0.95, 0.95, 0.9) if k != "Batterie" else (0.15, 0.3, 0.8)
    if k == "Batterie":
        e.ViewObject.Transparency = 50
vue.recompute()
