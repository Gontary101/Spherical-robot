# Contrôle des images du film GYRA Mk3

Le script compare toutes les images du MP4 final aux 22 segments, dans
l’ordre de montage. Il indique séparément les passages à revoir visuellement.
**Conserver la vérification de livraison par `deliver.py --verify`**. Elle contrôle
les sources, les reçus de rendu, le mixage, les chapitres et l’horodatage des
paquets. Le présent outil travaille sur les images vidéo décodées.

## Lancement

Utiliser Python 3.11 ou ultérieur avec NumPy, FFmpeg et FFprobe disponibles
dans le PATH. Les essais utilisent en plus l’encodeur libx264. Environnement
testé avec NumPy 1.26.4 et FFmpeg 7.1.5 sous Linux. Pour intégrer le contrôle,
placer `pictureqa.py`, `test_pictureqa.py`, `rehearsal.py` et ce guide dans un
sous-dossier de celui de `deliver.py`. Le script cherche ce module dans son
dossier puis le dossier parent. Ailleurs, passer `--delivery chemin/deliver.py`
aux commandes. Utiliser uniquement le fichier de confiance du projet, qui
est exécuté comme module Python.

Depuis le dossier du contrôle, remplacer les chemins d’exemple. Chaque
commande demande un nom de rapport neuf dans un répertoire existant.

```bash
P=python3
V=/chemin/vers/segments
D=/chemin/vers/cinema/deliver.py
F=/chemin/vers/film.mp4

"$P" -B pictureqa.py "$V" --delivery "$D" --shots r_parts home stairs --report extrait.json
"$P" -B pictureqa.py "$V" --delivery "$D" --all-segments --report segments.json
"$P" -B pictureqa.py "$V" --delivery "$D" --final "$F" --report images.json
```

La commande finale suffit à elle seule pour cette comparaison. Elle redécode
les segments et le film. Elle refuse une liste partielle. Les deux autres
commandes permettent une inspection en cours de production. L’ordre provient
toujours de `deliver.LENGTHS`, indépendamment de l’ordre des noms saisis.
Les fichiers attendus dans `V` portent des noms de la forme `r_parts.mp4`.

## Lire le résultat

| Code | `integrity` | Sens |
|---|---|---|
| 0 | `segments_decoded` | Les segments choisis ont été décodés. Aucun film final n’a été comparé. |
| 0 | `exact_pixels` | Les 3 043 images du montage complet correspondent aux références, dans l’ordre exact. |
| 1 | `different_pixels` | Au moins une empreinte diffère de celle du segment à la position attendue. |
| 1 | `decode_error` | Flux vidéo, format, longueur ou décodage invalide. |
| 2 | — | Corriger la sélection, les dépendances ou les chemins. Un rapport peut manquer. |

Les indices commencent à zéro. Les deux bornes de chaque intervalle sont
incluses. `local` se lit depuis le début du plan, `film` sur la chronologie
complète à 24 images/s, y compris pour un extrait. Pour un lecteur affichant
une durée, diviser l’indice global par 24. Un intervalle [a, b] couvre le
temps allant de a/24 inclus à (b+1)/24 exclu.

La vérification porte sur les trois plans Y, U et V de chaque image native
YUV 4:2:0 à 8 bits, soit 3 110 400 octets pour 1 920 × 1 080. Le décodeur
opère en ordre de présentation, sans rotation, changement de cadence ni
conversion de format. Il lit le flux jusqu’à sa fin et compte les images
réellement décodées. L’audio est ignoré dans cette comparaison.

- `shots[].pixels_sha256` contient le SHA-256 de chaque image de référence.
  `file_sha256` porte sur le fichier MP4 entier. Ce sont deux mesures
  différentes.
- `sequence_sha256` porte sur la concaténation ordonnée des empreintes
  binaires de 32 octets de chaque image. La comparaison examine aussi chaque
  empreinte séparément. `final.different_frames` compte tous les écarts.
- Dans `mismatches`, chaque intervalle indique la première empreinte attendue
  et celle reçue. `first_matching_reference` donne la première position
  connue de ce contenu dans le montage de référence, ou `null`. Deux images
  parfaitement identiques restent indiscernables.
- `inspect` compte les intervalles à revoir, par type. `shots[].visual.flags`
  donne leurs positions et les mesures. Les alertes portent sur les
  segments. Elles s’appliquent au programme lorsque ses pixels correspondent.
  Les coupes prévues ne déclenchent pas de détection de flash. `cuts` indique
  les variations de luma et les éventuelles répétitions exactes aux raccords
  entre plans contigus.

## Comment interpréter les alertes

Il s’agit de repères de visionnage. Un fondu, un arrêt volontaire, un
mouvement de caméra ou une roue en rotation peuvent produire des alertes
légitimes. Aucune alerte visuelle ne modifie le code d’intégrité. L’absence
de signal ne valide ni la qualité artistique, ni la sécurité vis-à-vis de
l’épilepsie photosensible. Les mesures de luma portent sur les valeurs vidéo
codées Y', sans conversion en lumière physique.

À part les empreintes exactes et les fractions noire et blanche, les
calculs utilisent des moyennes sur une grille fixe de 120 × 60 cellules.
Une cellule regroupe 16 × 18 pixels Y et 8 × 9 pixels de chaque composante
chromatique. Les seuils de revue sont les suivants.

| Signal | Critère |
|---|---|
| `black`, `white` | Au moins 99 % des pixels Y ≤ 24 ou Y ≥ 235. |
| `identical`, `identical_at_cut` | Deux images voisines ont la même empreinte YUV complète, dans le plan ou au raccord. |
| `near_static` | Au moins huit transitions consécutives avec variation absolue moyenne ≤ 0,35 pour Y et pour UV, et au plus 2 % des cellules dépassant 1 en Y. Les répétitions entièrement exactes sont déjà signalées. |
| `exposure_step` | Variation de Y moyen ≥ 9 sur une transition, avec au moins 65 % des cellules allant dans le même sens d’au moins 3. |
| `exposure_drift` | Variation de Y moyen ≥ 35 en douze transitions, avec au moins 65 % des cellules allant dans le même sens d’au moins 12. |
| `abrupt_change` | Écart Y absolu moyen ≥ 14 et ≥ 3,5 fois la médiane des six transitions voisines de chaque côté disponibles. |
| `pulse` | Retour en une à trois images. Amplitude Y ≥ 40 sur 8 % des cellules ou ≥ 12 sur 50 %, ou amplitude U ou V ≥ 32 sur 10 %. Les deux fronts sont de sens contraire, avec écart résiduel au plus égal à 45 % du plus petit front. |
| `flicker` | Sur au moins 12 % des mêmes cellules, cinq variations Y successives d’au moins 3 alternent en signe. Essai sur six échantillons espacés de 1 à 6 images. |

Pour le scintillement, `lag` indique cet espacement en images. `reversing_area`
est la fraction maximale de cellules concernées. Plusieurs espacements peuvent
signaler le même phénomène. Les mouvements de motifs contrastés peuvent imiter
ce signal, et de petites variations localisées peuvent passer sous les seuils.
Les flashes ou alternances qui chevauchent une coupe appellent un visionnage
des deux côtés du raccord.

## Reproduire les tests

```bash
PICTUREQA_DELIVERY="$D" "$P" -B -m unittest -v test_pictureqa
"$P" -B rehearsal.py "$V" --delivery "$D" > demonstration.json
```

Les tests créent deux segments synthétiques de six images chacun, de luma
identique et de chrominance différente. L’inversion de ces segments doit
échouer même si le nombre d’images et la durée sont intacts. Le test de
fichier volontairement corrompu peut faire afficher `moov atom not found`
par FFprobe. Il vérifie le refus du fichier.

La répétition facultative nécessite les deux vrais plans `r_parts` et `end`
de 72 images. Elle crée deux MP4 temporaires par copie des flux, dans le bon
ordre puis dans l’ordre inverse, et vérifie les deux résultats. Elle requiert
environ 40 Mo temporaires et la prise en charge des liens symboliques. Elle
utilise une chronologie de démonstration isolée de 144 images. Seule la
commande `pictureqa.py --final` sur les 22 plans contrôle le film entier.
