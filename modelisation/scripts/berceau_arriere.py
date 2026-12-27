# -*- coding: utf-8 -*-
"""
Berceau - MODULE ARRIÈRE (batterie + électronique de puissance).

Contenu :
  - cadre arrière "butée" (y = berceau_y_debut) : arrête la batterie, laisse passer les câbles EC5
  - cadre milieu et cadre de jonction en C (ouverts en bas : la batterie les traverse)
  - deux rails latéraux qui tiennent la batterie sur les côtés
  - plateau supérieur : module d'alimentation et embranchement 3 sorties (fentes pour colliers),
    capteur de température TMP102 sur une fenêtre au-dessus de la batterie ;
    la plaque de distribution XT60 est hors du tube, enrobée avec les ESC
  - 4 trous M3 + logements d'écrou pour la jonction avec le module avant

Impression conseillée : à l'envers, face supérieure du plateau sur le lit, sans support.
Fixé au bouchon arrière par 2 goujons (vis M3 x 30 + rondelle large, collées à l'époxy sur la face
intérieure du bouchon), 2 entretoises imprimées et 2 écrous serrés à la douille côté batterie
(avant de mettre la batterie). Produit aussi exports/entretoises_bouchon.stl (2 tubes, debout).
Exécuter via le pont. Produit pieces/berceau_arriere.FCStd et exports/berceau_arriere.stl
"""
import os
import runpy
import FreeCAD as App

MOD = r"C:\Users\theoy\Documents\Projets\ROV\modelisation"
C = runpy.run_path(os.path.join(MOD, "scripts", "berceau_commun.py"))
val, boite, cyl = C["val"], C["boite"], C["cyl"]

n = C["niveaux"]()
EPc = val("berceau_cadre_ep")
y0, y1 = n["y_debut"], n["y_coupe"]

print("Module arrière : y de %.1f à %.1f mm -> longueur %.1f mm (plateau imprimante %.0f mm)"
      % (y0, y1, y1 - y0, val("impr_y")))

# --- cadres ---
piece = C["cadre"](n, y0, n["yb0"] - y0, "butee")                       # cadre arrière = butée batterie
y_mil = (n["yb0"] + y1) / 2 - EPc / 2
piece = piece.fuse(C["cadre"](n, y_mil, EPc, "ouvert"))                 # cadre milieu
piece = piece.fuse(C["cadre"](n, y1 - EPc, EPc, "ouvert"))              # cadre de jonction

# --- plateau ---
piece = piece.fuse(C["plateau"](n, y0, y1))

# --- rails batterie ---
zr = val("berceau_rail_z_bas")
for s in (-1, 1):
    xa, xb = sorted((s * n["x_rail_in"], s * n["x_rail_out"]))
    piece = piece.fuse(boite(xa, xb, n["yb0"], y1, zr, n["zp0"] + 0.01))

# --- jonction avec le module avant ---
percages, logements, pts = C["fixations_jonction"](y1, "arriere")
piece = piece.cut(percages).cut(logements)

# --- fentes pour colliers autour de chaque composant ---
fant = C["fantomes"](n)
for nom in ("Alimentation", "Embranchement"):
    bb = fant[nom][0].BoundBox
    piece = piece.cut(C["fentes_collier"](bb.XMin, bb.XMax, bb.YMin, bb.YMax, n))

# --- fixation au bouchon arrière (anti-rotation + arrêt axial) : 2 goujons collés ---
# trou de passage dans le cadre arrière + lamage rond côté batterie (écrou serré à la douille)
fx, fz = val("fix_bouchon_x"), val("fix_bouchon_z")
fix_bouchon = [(-fx, fz), (fx, fz)]
for (x, z) in fix_bouchon:
    piece = piece.cut(C["trou_y"](x, z, y0 - 1, n["yb0"] - y0 + 2, val("vis_d")))
    piece = piece.cut(C["trou_y"](x, z, n["yb0"] - val("ecrou_ep") - 0.5, val("ecrou_ep") + 0.51, val("lamage_ecrou_d")))
# entretoises imprimées : de la tête de vis jusqu'au cadre arrière
y_tete = val("goujon_rondelle_ep") + val("goujon_tete_h")
L_ent = y0 - y_tete
entretoises_pos = None
for (x, z) in fix_bouchon:
    t = C["trou_y"](x, z, y_tete, L_ent, 8.0).cut(C["trou_y"](x, z, y_tete - 1, L_ent + 2, val("vis_d")))
    entretoises_pos = t if entretoises_pos is None else entretoises_pos.fuse(t)
import Part
entretoises_impr = None
for i in (0, 1):       # à plat sur le lit, debout
    t = Part.makeCylinder(4.0, L_ent, App.Vector(i * 15, 0, 0)).cut(
        Part.makeCylinder(val("vis_d") / 2, L_ent + 2, App.Vector(i * 15, 0, -1)))
    entretoises_impr = t if entretoises_impr is None else entretoises_impr.fuse(t)

# --- fenêtre sous le capteur de température (il voit la batterie à travers le plateau) ---
bb = fant["TMP102"][0].BoundBox
w = val("tmp_fenetre") / 2
piece = piece.cut(boite(bb.Center.x - w, bb.Center.x + w, bb.Center.y - w, bb.Center.y + w, n["zp0"] - 1, n["zp1"] + 1))

# --- passage des fils batterie -> plateau (côté batt_fils_cote) ---
# entaille dans le coin haut du cadre arrière (relie sa fenêtre au côté de la batterie)
piece = piece.cut(boite(*C["miroir"](n, 14, 35), y0 - 1, n["yb0"] + 1, -6, n["zp0"] + 0.01))
# encoche dans le plateau, du début du berceau jusqu'à y = yb0 + 22
piece = piece.cut(boite(*C["miroir"](n, 21, 34), y0 - 1, n["yb0"] + 22, n["zp0"] - 1, n["zp1"] + 1))

piece = piece.removeSplitter()

# --- vérifications ---
C["verifier"]("module arrière", piece, n, fant)
print("  Trous de jonction (x, z) : %s" % ", ".join("(%.0f, %.0f)" % p for p in pts))
print("  Goujons bouchon (x, z) : %s -> entraxe %.0f mm | entretoises Ø8 x %.1f mm"
      % (", ".join("(%.0f, %.0f)" % p for p in fix_bouchon), fix_bouchon[1][0] - fix_bouchon[0][0], L_ent))
r_rond = max(abs(complex(x, z)) for x, z in fix_bouchon) + val("goujon_rondelle_d") / 2
print("  Rondelle collée : bord à r = %.1f mm (zone utile r = %.1f) %s"
      % (r_rond, val("bouchon_zone_d") / 2, "OK" if r_rond < val("bouchon_zone_d") / 2 - 0.5 else "TROP PRÈS DE LA PAROI"))
inter = piece.common(entretoises_pos).Volume
print("  Entretoises / module arrière : %s" % ("OK" if inter < 1e-3 else "COLLISION %.1f mm3" % inter))
bb = piece.BoundBox
print("  Encombrement : %.1f x %.1f x %.1f mm -> impression à plat (plateau sur le lit), hauteur %.1f mm"
      % (bb.XLength, bb.YLength, bb.ZLength, bb.ZLength))

# --- enregistrement + vue de contrôle ---
C["enregistrer"]("berceau_arriere", "BerceauArriere", piece)
C["enregistrer"]("entretoises_bouchon", "Entretoises", entretoises_impr)
C["vue_controle"](n, {"BerceauArriere": piece, "EntretoisesBouchon": entretoises_pos}, fant)
