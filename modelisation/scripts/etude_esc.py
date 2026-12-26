# -*- coding: utf-8 -*-
"""
Étude d'implantation des 4 ESC dans le tube étanche.

Compare plusieurs dispositions en coupe (axe du tube = Z, longueur ESC le long de Z)
et calcule le jeu minimal entre les ESC et la paroi intérieure du tube.
Les dimensions viennent du tableur parametres#Params.

À exécuter via le pont (crée/actualise le document "etude_esc").
"""
import math
import FreeCAD as App
import FreeCADGui as Gui
import Part

P = App.getDocument("parametres").getObject("Params")
mm = lambda alias: float(P.get(alias).Value)  # valeur en mm

L = mm("esc_longueur")
W = mm("esc_largeur")
H = mm("esc_hauteur")
R_TUBE = mm("tube_d_int") / 2
JEU = mm("jeu_radial")
R_DISPO = R_TUBE - JEU          # rayon disponible pour la structure qui glisse dans le tube
PLAQUE = mm("plateau_ep")       # plaque support
ESPACE = 2.0                    # lame d'air entre ESC (refroidissement, câbles)


def rect(x0, y0, w, h, z0=0.0, length=L):
    return (x0, y0, w, h, z0, length)


def dispositions():
    """Chaque disposition : (nom, description, [rectangles ESC], [rectangles plaques], longueur occupée)"""
    out = []

    # A : 4 ESC sur la tranche, côte à côte, sur une plaque horizontale en dessous
    n = 4
    largeur = n * H + (n - 1) * ESPACE
    x = -largeur / 2
    escs = []
    y0 = -W / 2 + PLAQUE / 2
    for i in range(n):
        escs.append(rect(x + i * (H + ESPACE), y0, H, W))
    plaques = [rect(-largeur / 2, y0 - PLAQUE, largeur, PLAQUE)]
    out.append(("A", "4 sur la tranche côte à côte", escs, plaques, L))

    # B : pile de 4 à plat, intercalaires alu entre chaque ESC
    hauteur = 4 * H + 3 * PLAQUE
    y = -hauteur / 2
    escs, plaques = [], []
    for i in range(4):
        escs.append(rect(-W / 2, y, W, H))
        y += H
        if i < 3:
            plaques.append(rect(-W / 2, y, W, PLAQUE))
            y += PLAQUE
    out.append(("B", "pile de 4 à plat avec intercalaires", escs, plaques, L))

    # C : 2 ESC de chaque côté d'une plaque centrale verticale, 2 rangées en long
    escs, plaques = [], []
    for k in range(2):
        z0 = k * (L + ESPACE)
        escs.append(rect(-PLAQUE / 2 - H, -W / 2, H, W, z0))
        escs.append(rect(PLAQUE / 2, -W / 2, H, W, z0))
    plaques.append(rect(-PLAQUE / 2, -W / 2, PLAQUE, W, 0.0, 2 * L + ESPACE))
    out.append(("C", "2 x 2 sur plaque centrale, en long", escs, plaques, 2 * L + ESPACE))
    return out


def rayon_max(rects):
    r = 0.0
    for (x0, y0, w, h, _, _) in rects:
        for cx in (x0, x0 + w):
            for cy in (y0, y0 + h):
                r = max(r, math.hypot(cx, cy))
    return r


doc = App.listDocuments().get("etude_esc") or App.newDocument("etude_esc")
for o in list(doc.Objects):
    doc.removeObject(o.Name)

ECART = 2.6 * R_TUBE
print("Rayon intérieur tube : %.2f mm | rayon disponible (jeu déduit) : %.2f mm" % (R_TUBE, R_DISPO))
print("ESC : %.0f x %.0f x %.0f mm | lame d'air : %.1f mm | plaques : %.1f mm\n" % (L, W, H, ESPACE, PLAQUE))

for i, (nom, desc, escs, plaques, longueur) in enumerate(dispositions()):
    dx = i * ECART
    r = rayon_max(escs + plaques)
    marge = R_DISPO - r
    verdict = "OK" if marge >= 2.0 else ("JUSTE" if marge >= 0 else "NE RENTRE PAS")
    print("%s - %-40s rayon max %.2f mm | marge %+.2f mm | longueur %.0f mm -> %s"
          % (nom, desc, r, marge, longueur, verdict))

    tube = Part.makeCylinder(R_TUBE + mm("tube_paroi"), longueur, App.Vector(dx, 0, 0)).cut(
        Part.makeCylinder(R_TUBE, longueur, App.Vector(dx, 0, 0)))
    t = doc.addObject("Part::Feature", "Tube_" + nom)
    t.Shape = tube
    t.ViewObject.ShapeColor = (0.6, 0.8, 1.0)
    t.ViewObject.Transparency = 70

    for j, (x0, y0, w, h, z0, ln) in enumerate(escs):
        e = doc.addObject("Part::Feature", "ESC_%s%d" % (nom, j + 1))
        e.Shape = Part.makeBox(w, h, ln, App.Vector(dx + x0, y0, z0))
        e.ViewObject.ShapeColor = (0.85, 0.2, 0.2) if marge < 0 else ((1.0, 0.6, 0.1) if marge < 2 else (0.2, 0.7, 0.3))
    for j, (x0, y0, w, h, z0, ln) in enumerate(plaques):
        p = doc.addObject("Part::Feature", "Plaque_%s%d" % (nom, j + 1))
        p.Shape = Part.makeBox(w, h, ln, App.Vector(dx + x0, y0, z0))
        p.ViewObject.ShapeColor = (0.75, 0.75, 0.78)

doc.recompute()
