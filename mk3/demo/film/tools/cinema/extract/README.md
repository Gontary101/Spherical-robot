# GYRA Mk3 • Reproduire les données du lecteur 3D

Cette extraction reprend le plan de montage du film. Elle utilise la CAO
`854c76f` et les sources de tournage `242e07e`. Sur `main`, les révisions
`72319f5` et `ef4e9f8` contiennent les mêmes fichiers, respectivement.
Elle conserve les trajectoires et les références de cette édition, avec la
course révisée du tiroir et le détour de la vis de l’actionneur gauche. La
preuve de montage ne signale aucun défaut ni contact toléré. Sa portée reste
visuelle. Elle ne qualifie pas un montage physique.

## Produire et contrôler

Préparer une fois le dossier externe `$ROOT` comme indiqué dans
[le guide de production](../README.md) avec `produce.py stage`. Les fichiers
de CAO, prises et autres entrées restent hors du dépôt. Utiliser uniquement des
sources de confiance. Depuis ce sous-dossier, définir `$BPY` comme chemin vers
le Python de production et `$DEST` comme chemin absolu vers un nouveau dossier
**hors** de la zone de préparation. Prévoir au moins 350 Mo libres pour les
sorties. Les commandes suivantes ne lancent aucun rendu ni accès réseau.

```sh
"$BPY" -B -m unittest -q test_extract
"$BPY" -B export.py "$ROOT" "$DEST" --gzip
"$BPY" -B check.py "$DEST" --gzip
(cd "$DEST" && sha256sum -c SHA256SUMS)
```

L'environnement de référence utilise Python 3.11, bpy 5.0.1, NumPy 1.26.4 et
les bibliothèques de production du guide parent. Aucun projet de décor ni GPU
n'est requis après préparation. Le contrôle `check.py` seul demande Python 3.11
et NumPy. Garder les assertions actives. Sans compression, omettre `--gzip`
dans les deux commandes. Seuls les résultats conformes sont publiés dans
`$DEST`. Le script refuse de remplacer un dossier existant.

## Provenance et contrôles

- `export.py` vérifie les entrées de `produce.py` avant et après lecture et
  exige l'acceptation de la preuve de montage. Le plan du studio doit être
  identique dans la chronologie de départ et dans `../plan.json`. Le lecteur
  conserve l'empreinte du montage final. Le changement de prise sur le campus
  n'affecte pas les poses de l'assemblage.
- `reference.json` contient les empreintes des dix entrées robot de cette
  édition, dont le plan d’assemblage corrigé et sa preuve. L'extracteur
  demande une liste vide pour les défauts et les contacts tolérés.
- `check.py` exige les empreintes d'origine du manifeste et du binaire brut de
  247 701 672 octets. Il contrôle les associations, les maillages, les matrices
  et six poses témoins des 1 491 objets en coordonnées du studio. Les
  empreintes des dix images 55 à 64 proviennent d'une lecture indépendante
  en ordre inverse dans Blender. Elles couvrent les huit images susceptibles
  de changer à l'exposition ainsi que les deux images adjacentes. Les fichiers
  gzip sont vérifiés après décompression pour tenir compte des versions de zlib.
- `export-check.json` contient les mesures de l'extraction, dont sa durée.
  `check.json` consigne le contrôle indépendant et `SHA256SUMS` les empreintes
  locales. La durée varie d'une exécution à l'autre. Le manifeste et le binaire
  brut doivent rester identiques au bit près.

## Contenu

Le manifeste `manifest.json` décrit le fichier binaire `robot.bin`. La scène provient de la lecture effective de `r_assembly` dans Blender 5.0.1. Les 216 poses centrales du plan correspondent aux images 72 à 287 du montage, à 24 images par seconde et en numérotation depuis zéro. Pour retrouver les poses échantillonnées, lire aux indices entiers de 0 à 215. Le mode éclaté correspond à 0. La dernière pose correspond à 215. Le film applique aussi une durée d’exposition et rend des matériaux procéduraux, absents du lecteur.

## Lecture du fichier

Tous les indices commencent à zéro. Le binaire ordonne les octets du poids faible au poids fort. Les décalages de `offsets` se comptent en octets et les flux ne sont pas entrelacés. Dans cet exemple JavaScript, `m` est le manifeste et `b` est un ArrayBuffer contenant uniquement le binaire.

```js
const xyz = new Float32Array(b, m.offsets.positions, 3 * m.vertexCount)
const nrm = new Float32Array(b, m.offsets.normals, 3 * m.vertexCount)
const ids = new Uint32Array(b, m.offsets.indices, m.indexCount)
const mat = new Float32Array(b, m.offsets.matrices, m.frameCount * m.groupCount * 16)
function drawFrame(k, draw) {
  for (const o of m.objects) {
    const [main, floor] = o.frames ? o.frames[k] : [o.mesh, -1]
    const start = 16 * (k * m.groupCount + o.group)
    if (main >= 0) draw(m.meshes[main], mat.subarray(start, start + 16), o)
    if (floor >= 0) draw(m.meshes[floor], null, o)
  }
}
```

Dans cet exemple, `draw` reçoit le maillage, la matrice en colonnes et l’objet qui détermine la couleur et l’identité de sélection. Une matrice nulle signifie qu’il faut appliquer la matrice identité. Les indices sont globaux. Avec WebGL 2, l’appel correspondant est `gl.drawElements(gl.TRIANGLES, mesh.count, gl.UNSIGNED_INT, mesh.first * 4)`. Le couple `vertexFirst` et `vertexCount` donne la tranche des sommets propre au maillage. Avec Three.js et un tampon d’indices partagé, utiliser `setDrawRange(mesh.first, mesh.count)` et calculer la sphère de sélection à partir des bornes du maillage.

## Repère et animation

Le repère direct est exprimé en mètres et l’axe Z pointe vers le haut. Les coordonnées des sommets et normales sont locales au modèle CAO. Chaque matrice 4 × 4 convertit un point colonne local en point du studio recentré. La translation du studio Blender `[60,0,0]` a déjà été retirée. Les normales utilisent le bloc de rotation 3 × 3. Les objets des groupes ne nécessitent aucune transformation de parent supplémentaire. Les six bornes d’un maillage ou d’une image suivent l’ordre `[xmin,ymin,zmin,xmax,ymax,zmax]`. Les bornes des maillages sont locales et `frameBounds[k]` est l’enveloppe de l’ensemble des objets à l’image k.

L’indexation ne fusionne que les positions et normales rigoureusement identiques dans un même maillage. Elle conserve chaque triangle et les ruptures de normale. Les matrices sont lues après évaluation des courbes et des actions Blender. Le fichier ne contient pas les sous-images destinées au flou de mouvement.

Les patins et la bande de roulement sont conservés dans leur forme CAO nominale. Le film applique une déformation supplémentaire au contact du sol lors de la pose finale, avec un maillage localement raffiné. Le lecteur ne reproduit pas cette empreinte. La géométrie nominale descend ainsi de 3,25 mm sous le plan Z = 0 à l’image 205 et de 2,06 mm à l’image 215. Un observateur sans plancher permet de l’examiner intégralement.

Les 35 câbles possèdent chacun une table `frames` de 216 paires d’indices de maillages. Le premier maillage suit la pose du groupe. Le second reste au sol avec la matrice identité. La valeur −1 indique l’absence de la portion concernée. Pendant la pose d’un câble, les deux portions peuvent être visibles ensemble. Elles gardent la même référence lors de la sélection. Elles reproduisent les portions de tube construites dans l’animation. Le champ `mesh` de chaque câble désigne son maillage de référence après pose.

## Correspondance des pièces

- `parts` contient les 1 261 références CAO. Pour chaque référence, `objects` donne les indices des objets associés. Les valeurs `bounds` et `center` viennent de la CAO et sont arrondies. `note` reprend le champ de rattachement `part_of`. La valeur `massKg` est la masse de la référence arrondie à cinq décimales dans la CAO, jamais la masse de chacun des objets issus de sa séparation. Le total de ces valeurs ne représente pas la masse simulée dans toutes les prises.
- `objects` contient 1 491 objets individuels. `name` est le nom de montage et `part` retrouve la référence, y compris pour les cellules séparées. `group` est l’indice dans les 1 038 trajectoires nommées `groups`. `units` associe un nom de sous-ensemble à chaque trajectoire. `unitParents` permet de remonter la hiérarchie. `body` est le corps du robot, `sub` le sous-système et `kind` la catégorie.
- `color` contient le triplet RVB linéaire de base du matériau `look`. `metallic` et `roughness` sont ses valeurs nominales. `clear` indique le matériau transparent. L’éclairage, les effets de surface et la texture procédurale du film dépendent du moteur de rendu.
- `joints` contient 454 assemblages vissés indexés par le nom de leur vis. `members` référence les pièces associées. `seat` est en mètres, `n` est la direction de l’axe et les cotes `d`, `L` et `grip` sont en millimètres. `links` contient les 780 triplets de liaison entre deux références avec la note d’origine. `locks` conserve les indications de verrouillage. Les matrices tiennent déjà compte des mouvements des pièces.
