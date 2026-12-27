# GYRA Mk3 · Table de montage

Ce lecteur hors ligne donne accès au plan d'assemblage de neuf secondes.
Il conserve les 216 poses centrales du plan, les 1 261 références, les 454
liaisons vissées, les 35 câbles et les 1 038 mouvements. Il suit les résultats
de Blender, y compris les déformations des câbles.

## Utilisation

Télécharger le HTML et l'ouvrir dans un navigateur récent doté de WebGL 2
et de la décompression gzip intégrée. Le fichier se suffit à lui-même.
Le mode intégral exige plus de mémoire et une accélération graphique efficace.
La géométrie au repos vient de l'[export Blender contrôlé](../extract/).
Le mode léger simplifie les maillages à l'affichage. Aucune référence
de pièce ne disparaît lors de cette simplification.

- Cliquer sur **Éclaté** pour voir la disposition initiale et sur le bouton
  de lecture pour suivre le montage. Les flèches permettent le pas à pas.
- Faire glisser pour tourner, maintenir Maj pour déplacer, utiliser la molette
  ou deux doigts pour zoomer. F recadre la vue. R retourne à la vue initiale.
- Choisir une pièce ou un point d'intérêt. Le double clic isole la pièce.
  La fiche indique les masses arrondies de la CAO, les liaisons et les
  pièces associées. La recherche utilise le nom français et la référence.
- Activer **Coupe** et déplacer le plan. Le plan coupe des triangles ouverts.
  Son liseré orange aide à repérer la limite et ne mesure aucune épaisseur.
- Une lecture trop lente peut sauter des poses en temps réel. En pas à pas,
  chaque pose reste disponible. L'affichage suit l'indice de la pose centrale
  et omet le flou d'exposition. Les résistances et les jeux de fabrication
  relèvent des essais mécaniques.

## Reproduction

Le dossier d'entrée doit contenir l'export 47 [décrit ici](../extract/README.md),
les deux fichiers bruts et leurs versions gzip. Les empreintes des données
décompressées sont fixées dans `build.py`. La vérification des empreintes
porte sur l'octet et tolère les différentes représentations gzip d'un même
contenu. La fabrication de l'aperçu utilise Node.js et meshoptimizer 0.25.0.
Ces outils ne sont utilisés qu'à la construction.

```bash
mkdir -p "$REDUCED" "$OUTPUT" "$DEPENDENCIES"
npm install --prefix "$DEPENDENCIES" --ignore-scripts --no-save meshoptimizer@0.25.0
export NODE_PATH="$DEPENDENCIES/node_modules"
node preview.cjs "$EXPORT" "$REDUCED"
python3.11 -B build.py "$EXPORT" "$REDUCED" "$OUTPUT/GYRA-Montage-Leger.html" --light
python3.11 -B build.py "$EXPORT" "$REDUCED" "$OUTPUT/GYRA-Montage.html"
```

Le contrôle d'intégration utilise Playwright et Chromium, avec rendu logiciel
possible sur Linux. Indiquer un navigateur installé via `CHROMIUM` ou installer
celui de Playwright. Le programme ouvre un serveur local temporaire sur
l'adresse de bouclage, accepte uniquement le HTML en cours de test, refuse
toute autre requête du lecteur et se ferme à la fin de l'essai.

```bash
npm install --prefix "$DEPENDENCIES" --ignore-scripts --no-save playwright
export CHROMIUM=/usr/bin/chromium
node smoke.cjs "$OUTPUT/GYRA-Montage-Leger.html" "$OUTPUT/essai-leger"
node smoke.cjs "$OUTPUT/GYRA-Montage.html" "$OUTPUT/essai-integral" --short
```

Les deux contrôles incluent le chargement, la sélection par pixel, l'isolement,
le plan de coupe, la recherche à partir d’un nom français, le curseur
d'assemblage, le groupe des câbles et l'ouverture sur un petit écran.
L'essai étendu exerce tous les filtres et la lecture. Le tampon de sélection
possède une seule valeur par pixel afin de ne pas confondre deux références
adjacentes à cause de l'anticrénelage.

| Donnée | Intégrale | Légère |
| --- | ---: | ---: |
| Triangles stockés, variantes de câbles comprises | 3 014 402 | 521 244 |
| Triangles de la pose assemblée | 2 864 518 | 371 360 |
| Objets de la pose assemblée | 1 491 | 1 491 |
| Références | 1 261 | 1 261 |

L'outil couvre les pièces du film. Pour les contrôles de montage et les écarts
entre cette architecture et les essais, voir la [note d'édition](../../../../../handoff/film_edition.md).
