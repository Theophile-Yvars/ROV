# Modélisation 3D du ROV

Conception mécanique du ROV avec FreeCAD 1.0.

## Organisation

| Dossier | Contenu |
|---|---|
| `pieces/` | Pièces FreeCAD (`.FCStd`) et leurs STL : supports batterie, core, caméra… |
| `bridge/` | Pont en direct entre Claude Code et la session FreeCAD ouverte |
| `scripts/` | Scripts Python FreeCAD paramétriques (génèrent les pièces) |
| `exports/` | STL / STEP générés pour l'impression et l'usinage |

## Paramètres centraux

Toutes les dimensions partagées (tube, anneaux, tige, Pi, moteurs…) sont définies
**une seule fois** dans [`parametres.py`](parametres.py).

- `parametres.FCStd` (tableur `Params`) est **généré** à partir de ce fichier :
  ne pas le modifier à la main.
- Après une modification de `parametres.py`, lancer `scripts/sync_parametres.py`
  (via le pont, ou `freecadcmd scripts/sync_parametres.py`).
- Dans une pièce, utiliser un paramètre dans une cote ou une propriété avec l'expression
  `parametres#Params.<alias>`, par exemple `parametres#Params.anneau_d_ext`.
  La pièce doit être enregistrée avant de pouvoir faire référence au tableur.
- Les valeurs `[à confirmer]` sont surlignées en orange dans le tableur.

## Pont en direct

`bridge/ROV_Bridge.FCMacro` surveille `bridge/inbox/`. Chaque fichier `.py` déposé
y est exécuté dans la session FreeCAD ouverte. Le résultat est écrit dans
`bridge/outbox/<nom>.log` et le script est archivé dans `bridge/done/`.

Lancer : FreeCAD → Macro → Macros… → `ROV_Bridge.FCMacro` → Exécuter.
Relancer la macro l'arrête.

Fonctions disponibles dans les scripts : `doc()`, `clear()`, `snap("image.png", view="iso")`.

> La macro exécute tout fichier `.py` déposé dans `inbox/` : l'arrêter quand elle ne sert pas.
