# -*- coding: utf-8 -*-
"""
Étude d'implantation de l'électronique dans le tube étanche (ESC hors du tube).

Repère (même convention que les pièces existantes) :
  - axe du tube = Y ; y = 0 côté bouchon arrière, y = tube_longueur au plan du dôme (avant)
  - Z vers le haut, X vers la droite.

Compare deux dispositions, vérifie pour chaque bloc :
  - le jeu avec la paroi intérieure (rayon disponible = tube_d_int/2 - jeu_radial)
  - les collisions entre blocs
  - la longueur utilisée et la place libre côté bouchon (passage des câbles)
  - le centre de gravité du contenu
Dimensions lues dans parametres#Params. À exécuter via le pont.
"""
import math
import FreeCAD as App
import Part

P = App.getDocument("parametres").getObject("Params")


def v(alias):
    q = P.get(alias)
    return float(q.Value) if hasattr(q, "Value") else float(q)


R_TUBE = v("tube_d_int") / 2
R_DISPO = R_TUBE - v("jeu_radial")
LT = v("tube_longueur")
EP = v("plateau_ep")
GAP = 3.0  # espace entre blocs voisins

# Masses (g) ; les approximations sont signalées dans le rapport
M = {
    "Batterie": v("batt_masse") * 1000 if v("batt_masse") < 10 else v("batt_masse"),
    "Pi": 46.0, "Camera": 10.0, "UBEC": 41.0,
    "ADS1115": 4.0, "Alimentation": 10.0, "Distribution": 30.0, "Plateau": 25.0,
}


def box(name, x0, x1, y0, y1, z0, z1, color, masse=None):
    return {"name": name, "x": (x0, x1), "y": (y0, y1), "z": (z0, z1),
            "color": color, "m": M.get(name.split("_")[0], 0.0) if masse is None else masse}


def disposition_en_ligne():
    """Caméra | Pi | batterie en ligne ; tige de guidage centrale conservée (batterie sur plateau relevé)."""
    cam_l, cam_w, cam_h = v("cam_longueur"), v("cam_hauteur"), v("cam_largeur")
    pi_w, pi_l, pi_h = v("pi_largeur"), v("pi_longueur"), v("pi_hauteur")
    b_w, b_l, b_h = v("batt_largeur"), v("batt_longueur"), v("batt_hauteur")
    y_cam0 = LT - cam_w
    y_pi1 = y_cam0 - GAP
    y_pi0 = y_pi1 - pi_l
    y_b1 = y_pi0 - GAP
    y_b0 = y_b1 - b_l
    zb0 = -28.5 + EP            # plateau batterie relevé dans support-batterie
    blocs = [
        box("Camera", -cam_l / 2, cam_l / 2, y_cam0, LT, -cam_h / 2, cam_h / 2, (0.2, 0.2, 0.2)),
        box("Plateau_pi", -30, 30, y_pi0, y_pi1, -24, -24 + EP, (0.75, 0.75, 0.78)),
        box("Pi", -pi_w / 2, pi_w / 2, y_pi0, y_pi1, -20, -20 + pi_h, (0.1, 0.6, 0.2)),
        box("Plateau_batt", -25, 25, y_b0, y_b1, -28.5, zb0, (0.75, 0.75, 0.78)),
        box("Batterie", -b_w / 2, b_w / 2, y_b0, y_b1, zb0, zb0 + b_h, (0.15, 0.3, 0.8)),
        box("Tige", -v("tige_d") / 2, v("tige_d") / 2, max(y_b0, 0), LT - cam_w,
            -v("tige_excentre") - v("tige_d") / 2, -v("tige_excentre") + v("tige_d") / 2, (0.5, 0.5, 0.5), 5.0),
    ]
    # électronique légère au-dessus de la batterie
    z = zb0 + b_h + EP
    blocs += [
        box("Plateau_haut", -25, 25, y_b0, y_b1, z - EP, z, (0.75, 0.75, 0.78)),
        box("UBEC", -24, -24 + v("ubec_largeur"), y_b0 + 3, y_b0 + 3 + v("ubec_longueur"), z, z + v("ubec_hauteur"), (0.9, 0.5, 0.1)),
        box("ADS1115", 1, 1 + v("adc_largeur"), y_b0 + 3, y_b0 + 3 + v("adc_longueur"), z, z + v("adc_hauteur"), (0.6, 0.1, 0.6)),
        box("Alimentation", -24, -24 + v("alim_largeur"), y_b0 + 72, y_b0 + 72 + v("alim_longueur"), z, z + v("alim_hauteur"), (0.9, 0.8, 0.1)),
        box("Distribution", 1, 1 + v("distrib_largeur"), y_b0 + 35, y_b0 + 35 + v("distrib_longueur"), z, z + v("distrib_hauteur"), (0.8, 0.2, 0.2)),
    ]
    return "1 - en ligne (tige centrale conservée)", blocs


def disposition_superposee():
    """Batterie au fond, Pi au-dessus de la batterie, électronique légère derrière la Pi."""
    cam_l, cam_w, cam_h = v("cam_longueur"), v("cam_hauteur"), v("cam_largeur")
    pi_w, pi_l, pi_h = v("pi_largeur"), v("pi_longueur"), v("pi_hauteur")
    b_w, b_l, b_h = v("batt_largeur"), v("batt_longueur"), v("batt_hauteur")
    zb0 = -math.sqrt(R_DISPO ** 2 - (b_w / 2) ** 2) + 0.5   # batterie au plus bas, 0.5 mm de la paroi
    zb1 = zb0 + b_h
    zp0 = zb1 + 0.5                  # plateau principal posé sur la batterie
    zp1 = zp0 + EP
    zpi0 = zp1 + 0.5                 # entretoises très basses (0.5 mm)
    pi_h = pi_h + v("pi_cooler_h")
    y_cam0 = LT - cam_w
    y_pi1 = y_cam0 - GAP
    y_pi0 = y_pi1 - pi_l
    y_b0 = 15.0                      # 15 mm libres côté bouchon pour les câbles
    y_b1 = y_b0 + b_l
    y_e = y_b0 + 3                   # électronique légère sur le plateau, derrière la Pi
    blocs = [
        box("Camera", -cam_l / 2, cam_l / 2, y_cam0, LT, -cam_h / 2, cam_h / 2, (0.2, 0.2, 0.2)),
        box("Batterie", -b_w / 2, b_w / 2, y_b0, y_b1, zb0, zb1, (0.15, 0.3, 0.8)),
        box("Plateau", -30, 30, y_b0, y_pi1, zp0, zp1, (0.75, 0.75, 0.78)),
        box("Pi", -pi_w / 2, pi_w / 2, y_pi0, y_pi1, zpi0, zpi0 + pi_h, (0.1, 0.6, 0.2)),
        box("UBEC", -27, -27 + v("ubec_largeur"), y_e, y_e + v("ubec_longueur"), zp1, zp1 + v("ubec_hauteur"), (0.9, 0.5, 0.1)),
        box("ADS1115", 2, 2 + v("adc_largeur"), y_e, y_e + v("adc_longueur"), zp1, zp1 + v("adc_hauteur"), (0.6, 0.1, 0.6)),
        box("Alimentation", 1, 1 + v("alim_largeur"), y_e + v("adc_longueur") + GAP,
            y_e + v("adc_longueur") + GAP + v("alim_longueur"), zp1, zp1 + v("alim_hauteur"), (0.9, 0.8, 0.1)),
        box("Distribution", -v("distrib_largeur") / 2, v("distrib_largeur") / 2,
            y_e + v("ubec_longueur") + GAP, y_e + v("ubec_longueur") + GAP + v("distrib_longueur"),
            zp1, zp1 + v("distrib_hauteur"), (0.8, 0.2, 0.2)),
    ]
    return "2 - superposée (batterie au fond, Pi au-dessus)", blocs


def r_max(b):
    return max(math.hypot(x, z) for x in b["x"] for z in b["z"])


def chevauche(a, b):
    return all(min(a[k][1], b[k][1]) - max(a[k][0], b[k][0]) > 1e-6 for k in ("x", "y", "z"))


def analyser(nom, blocs):
    print("=" * 78)
    print(nom)
    ok = True
    for b in blocs:
        marge = R_DISPO - r_max(b)
        etat = "OK" if marge >= 2 else ("JUSTE" if marge >= 0 else "TOUCHE LA PAROI")
        if marge < 0:
            ok = False
        print("  %-14s marge paroi %+6.2f mm  %s" % (b["name"], marge, etat))
        b["marge"] = marge
    for i, a in enumerate(blocs):
        for b in blocs[i + 1:]:
            if chevauche(a, b):
                ok = False
                print("  COLLISION : %s / %s" % (a["name"], b["name"]))
    y0 = min(b["y"][0] for b in blocs if b["name"] != "Tige")
    y1 = max(b["y"][1] for b in blocs)
    if y0 < 0 or y1 > LT + 1e-6:
        ok = False
    print("  Longueur occupée : %.1f mm (de y=%.1f à y=%.1f) | libre côté bouchon : %.1f mm"
          % (y1 - y0, y0, y1, y0))
    m = sum(b["m"] for b in blocs)
    cy = sum(b["m"] * (b["y"][0] + b["y"][1]) / 2 for b in blocs) / m
    cz = sum(b["m"] * (b["z"][0] + b["z"][1]) / 2 for b in blocs) / m
    print("  Masse du contenu : %.0f g | centre de gravité : y=%.1f mm, z=%+.1f mm" % (m, cy, cz))
    for b in blocs:
        if b["name"] == "Pi":
            demi = (b["x"][1] - b["x"][0]) / 2
            h_max = math.sqrt(R_DISPO ** 2 - demi ** 2) - b["z"][0]
            print("  Hauteur max admissible de la Pi (ports sur toute la largeur) : %.1f mm (actuelle %.1f mm)"
                  % (h_max, b["z"][1] - b["z"][0]))
    print("  VERDICT : %s" % ("RENTRE" if ok else "NE RENTRE PAS"))
    return ok


doc = App.listDocuments().get("implantation_tube") or App.newDocument("implantation_tube")
for o in list(doc.Objects):
    doc.removeObject(o.Name)

print("Rayon disponible : %.2f mm | longueur du tube : %.0f mm" % (R_DISPO, LT))
print("Masses approximatives (à affiner) : Pi 46 g, ADS1115 4 g, alimentation 10 g, distribution 30 g, plateaux 25 g")

for i, (nom, blocs) in enumerate([disposition_en_ligne(), disposition_superposee()]):
    analyser(nom, blocs)
    dx = i * 3 * R_TUBE
    tube = Part.makeCylinder(R_TUBE + v("tube_paroi"), LT, App.Vector(dx, 0, 0), App.Vector(0, 1, 0)).cut(
        Part.makeCylinder(R_TUBE, LT, App.Vector(dx, 0, 0), App.Vector(0, 1, 0)))
    dome = Part.makeSphere(v("dome_r_ext"), App.Vector(dx, LT, 0), App.Vector(0, 1, 0), 0, 90).cut(
        Part.makeSphere(v("dome_r_ext") - v("tube_paroi"), App.Vector(dx, LT, 0), App.Vector(0, 1, 0), 0, 90))
    t = doc.addObject("Part::Feature", "Tube%d" % (i + 1))
    t.Shape = tube.fuse(dome)
    t.ViewObject.ShapeColor = (0.6, 0.8, 1.0)
    t.ViewObject.Transparency = 80
    for b in blocs:
        o = doc.addObject("Part::Feature", "%s_%d" % (b["name"], i + 1))
        o.Shape = Part.makeBox(b["x"][1] - b["x"][0], b["y"][1] - b["y"][0], b["z"][1] - b["z"][0],
                               App.Vector(dx + b["x"][0], b["y"][0], b["z"][0]))
        col = b["color"] if b["marge"] >= 0 else (1.0, 0.0, 0.0)
        o.ViewObject.ShapeColor = col
doc.recompute()
