# -*- coding: utf-8 -*-
"""
Berceau - MODULE AVANT (Raspberry Pi 5 + caméra) et SUPPORT CAMÉRA.

Module avant :
  - cadre de jonction en C (vis M3 vers le module arrière, têtes de vis côté avant)
  - rails latéraux jusqu'au bout de la batterie + cadre de butée avant de la batterie
  - plateau avec grande ouverture sous la Pi (soudures traversantes) et 4 îlots d'appui
    percés pour vis M2.5 autotaraudeuses ; ports de la Pi orientés vers l'arrière
  - cadre avant qui reçoit le support caméra (2 vis M3 + écrous)
  - bac sous la Pi, entre la butée batterie et le cadre avant : UBEC (en travers), IMU BNO055
    et ADS1115, tenus par colliers ; encoches latérales dans le plateau pour monter les câbles
  Impression : à l'envers, dessus du plateau sur le lit. Le fond du bac fait un pont de ~47 mm
  entre deux cadres (bon refroidissement, ou supports sous le fond).

Support caméra (pièce séparée) :
  - plaque verticale, objectif sur l'axe du tube au plan du dôme
  - 4 entretoises percées pour vis M2 autotaraudeuses, fenêtre pour le connecteur du câble
  Impression : à plat, entretoises vers le haut.

Exécuter via le pont.
"""
import os
import runpy

MOD = r"C:\Users\theoy\Documents\Projets\ROV\modelisation"
C = runpy.run_path(os.path.join(MOD, "scripts", "berceau_commun.py"))
val, boite, cyl, trou_y, trou_z, hexagone_y = (C[k] for k in ("val", "boite", "cyl", "trou_y", "trou_z", "hexagone_y"))

n = C["niveaux"]()
EPc = val("berceau_cadre_ep")
y0 = n["y_coupe"]
y_fin = n["y_supcam0"]                     # le module s'arrête contre le support caméra
print("Module avant : y de %.1f à %.1f mm -> longueur %.1f mm" % (y0, y_fin, y_fin - y0))

# ------------------------------------------------------------------ module avant
piece = C["cadre"](n, y0, EPc, "ouvert")                                   # jonction
y_butee = n["yb1"] + val("berceau_jeu_batt")
piece = piece.fuse(C["cadre"](n, y_butee, EPc, "butee"))                  # butée avant batterie
# bac sous la Pi (remplace l'ancien cadre intermédiaire plein)
bz = n["bac_z"]
fond = boite(-50, 50, n["bac_y0"] - 0.1, n["bac_y1"] + 0.1, bz - 2, bz).common(cyl(n["R_ext"], 0, n["LT"]))
piece = piece.fuse(fond)

# cadre avant : disque plein sous le plateau, fenêtre centrale pour le câble caméra
y_cav = y_fin - EPc
cav = cyl(n["R_ext"], y_cav, EPc).cut(boite(-50, 50, y_cav - 1, y_fin + 1, n["zp1"], 50))
cav = cav.cut(boite(-12, 12, y_cav - 1, y_fin + 1, -18, n["zp0"]))
piece = piece.fuse(cav)

piece = piece.fuse(C["plateau"](n, y0, y_fin))

zr = val("berceau_rail_z_bas")
for s in (-1, 1):
    xa, xb = sorted((s * n["x_rail_in"], s * n["x_rail_out"]))
    piece = piece.fuse(boite(xa, xb, y0 + EPc, y_butee + 0.01, zr, n["zp0"] + 0.01))

# ouverture sous la Pi, en gardant 4 îlots d'appui autour des trous
pi_w = val("pi_largeur")
fenetre = boite(-pi_w / 2, pi_w / 2, n["y_pi0"], n["y_pi1"], n["zp0"] - 1, n["zp1"] + 1)
ilot = 8.0
for (x, y) in n["pi_trous"]:
    xa, xb = (x - ilot / 2, pi_w / 2 + 3) if x > 0 else (-pi_w / 2 - 3, x + ilot / 2)
    fenetre = fenetre.cut(boite(xa, xb, y - ilot / 2, y + ilot / 2, n["zp0"] - 2, n["zp1"] + 2))
# traverse de rigidité au milieu (zone sans soudure traversante)
y_tr = (n["pi_trous"][0][1] + n["pi_trous"][1][1]) / 2
fenetre = fenetre.cut(boite(-pi_w / 2 - 3, pi_w / 2 + 3, y_tr - 3, y_tr + 3, n["zp0"] - 2, n["zp1"] + 2))
piece = piece.cut(fenetre)

# avant-trous M2.5 dans les îlots (le rail ou le cadre en dessous donne de la profondeur)
for (x, y) in n["pi_trous"]:
    piece = piece.cut(trou_z(x, y, n["zp1"] + 0.01, 8.0, val("pi_vis_auto_d")))

# jonction : passages de vis (têtes côté avant)
percages, _, pts = C["fixations_jonction"](y0 + EPc, "avant")
piece = piece.cut(percages)

# fixation du support caméra : 2 vis M3, écrous côté arrière du cadre avant
fix_cam = [(-19.0, -10.0), (19.0, -10.0)]
for (x, z) in fix_cam:
    piece = piece.cut(trou_y(x, z, y_cav - 1, EPc + 2, val("vis_d")))
    piece = piece.cut(hexagone_y(x, z, y_cav - 0.01, val("ecrou_ep"), val("ecrou_plats")))

# fentes pour colliers dans le fond du bac
fant = C["fantomes"](n)
zf = (bz - 3, bz + 1)
for nom, travers in (("UBEC", True), ("IMU", False), ("ADS1115", True)):
    bb = fant[nom][0].BoundBox
    piece = piece.cut(C["fentes_collier"](bb.XMin, bb.XMax, bb.YMin, bb.YMax, n, z=zf, travers=travers))
# encoches latérales dans le plateau : câbles du bac vers la Pi
for sx in (-1, 1):
    xa, xb = sorted((sx * 30.0, sx * 37.0))
    piece = piece.cut(boite(xa, xb, n["bac_y0"] + 2, n["bac_y0"] + 16, n["zp0"] - 1, n["zp1"] + 1))

piece = piece.removeSplitter()

# ------------------------------------------------------------------ support caméra
ys0, ys1 = n["y_supcam0"], n["y_supcam1"]
dz = val("cam_objectif_dz")
zc = -dz                                    # centre des trous (objectif sur l'axe z = 0)
sup = boite(-25, 25, ys0, ys1, -22, 16).common(cyl(n["R_ext"], ys0 - 1, ys1 - ys0 + 2))
# fenêtre derrière le connecteur du câble caméra (bord bas de la carte, sous les trous du bas)
z_trous_bas = zc - val("cam_trous_y") / 2
sup = sup.cut(boite(-11, 11, ys0 - 1, ys1 + 1, z_trous_bas - 9.5, z_trous_bas - 2.6))
# entretoises + avant-trous M2
for sx in (-1, 1):
    for sz in (-1, 1):
        x, z = sx * val("cam_trous_x") / 2, zc + sz * val("cam_trous_y") / 2
        sup = sup.fuse(C["trou_y"](x, z, ys1, val("cam_entretoise_h"), 4.5))
        sup = sup.cut(C["trou_y"](x, z, ys0 - 1, ys1 - ys0 + val("cam_entretoise_h") + 2, val("cam_vis_auto_d")))
for (x, z) in fix_cam:
    sup = sup.cut(C["trou_y"](x, z, ys0 - 1, ys1 - ys0 + 2, val("vis_d")))
sup = sup.removeSplitter()

# ------------------------------------------------------------------ contrôles
fant = C["fantomes"](n)
C["verifier"]("module avant", piece, n, fant)
C["verifier"]("support caméra", sup, n, fant)
inter = piece.common(sup).Volume
print("  Module avant / support caméra : %s" % ("OK" if inter < 1e-3 else "COLLISION %.1f mm3" % inter))
bb = piece.BoundBox
print("  Module avant : %.1f x %.1f x %.1f mm (impression à plat, hauteur %.1f mm)"
      % (bb.XLength, bb.YLength, bb.ZLength, bb.ZLength))
print("  Trous Pi (x, y) : %s" % ", ".join("(%.1f, %.1f)" % p for p in n["pi_trous"]))
print("  Objectif caméra : y = %.1f (plan du dôme = %.1f), sur l'axe du tube" % (n["LT"], n["LT"]))

C["enregistrer"]("berceau_avant", "BerceauAvant", piece)
C["enregistrer"]("support_camera", "SupportCamera", sup)

# vue d'ensemble avec le module arrière s'il est ouvert
pieces = {"BerceauAvant": piece, "SupportCamera": sup}
import FreeCAD as App
arr = App.listDocuments().get("berceau_arriere")
if arr and arr.getObject("BerceauArriere"):
    pieces["BerceauArriere"] = arr.getObject("BerceauArriere").Shape
    inter = pieces["BerceauArriere"].common(piece).Volume
    print("  Module arrière / module avant : %s" % ("OK" if inter < 1e-3 else "COLLISION %.1f mm3" % inter))
C["vue_controle"](n, pieces, fant)
