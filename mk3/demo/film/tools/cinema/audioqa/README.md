# Contrôle du son du film GYRA Mk3

`audioqa.py` compare le programme AAC décodé du MP4 au master 24 bits approuvé.
Il contrôle les horloges, la fidélité des deux canaux et les décalages locaux.
Conserver `deliver.py --verify` pour la conformité de la livraison, et
`pictureqa.py` pour les images. Le résultat décrit le respect du mix au
montage. L’accord artistique des sons avec les gestes reste à apprécier à l’écoute.

## Lancement

Utiliser Python 3.11 ou ultérieur, NumPy et les commandes FFmpeg et FFprobe.
Les essais ont utilisé NumPy 2.5.3 et FFmpeg 7.1.5 sous Linux. Depuis le
répertoire `tools/cinema/audioqa`, choisir un nom de rapport neuf.

```bash
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
P=python3
M=/workspace/GYRA-Gravite-Master.wav
F=/workspace/GYRA-Mk3-Gravite.mp4

"$P" -B audioqa.py "$M" "$F" --report son.json
```

Le script attend le journal du même nom que le WAV, avec le suffixe `.json`.
L’option `--journal chemin.json` permet de le déplacer. Les deux empreintes SHA-256
approuvées sont celles de `cinema/edition.json`. Le script en conserve une copie
indépendante. Le rapport identifie aussi le MP4 et le script par leurs empreintes.

| Code | `integrity` | Sens |
|---|---|---|
| 0 | `consistent` | Les horloges et les comparaisons demandées concordent. |
| 1 | `rejected` | Au moins un écart dépasse un seuil. Voir `issues`. |
| 1 | `invalid` | Source, horodatage ou décodage invalide. Voir `error`. |
| 2 | — | Vérifier les chemins, les arguments et les dépendances. Le rapport peut manquer. |

`audio.matches_control` compare les données comprimées au témoin local,
sans dépendre de l’entrelacement avec l’image. L’empreinte porte sur la
concaténation des SHA-256 binaires des 5 945 charges AAC dans l’ordre,
amorçage compris. Un changement de version ou de plate-forme de l’encodeur
peut modifier ces octets. En cas d’écart, examiner la provenance du flux.
Pour exiger aussi l’identité des charges avec le témoin FFmpeg
`7.1.5-0+deb13u1`, ajouter `--exact-aac`.

## Ce que mesure le rapport

Les temps sont exprimés en **paires stéréo** depuis zéro, borne supérieure exclue.
Chaque image à 24 i/s correspond à 2 000 paires à 48 kHz. Un `lag` positif
indique un retard du son du film. Le signal est comparé sans recalage et sans
correction de niveau. Les tableaux par canal suivent l’ordre gauche, droite.

* **Horloges.** Le contrôle vérifie les 3 043 PTS vidéo classés par ordre de
  présentation et les PTS, DTS, durées et consignes de suppression AAC-LC.
  Le format de `deliver.py` comporte un paquet à −1 024 et une consigne de
  sauter 1 024 paires. FFmpeg applique cette consigne au décodage. Le dernier
  paquet commence à 6 085 632 et apporte 368 paires utiles. Comme dans
  `deliver.py`, `atrim=end_sample=6086000` précède la mesure et laisse de côté
  les 656 paires de bourrage éventuelles. Un programme court échoue.
* **Niveaux.** Le filtre `ebur128=peak=true` mesure le programme entier.
  Les seuils de livraison sont −16 ± 0,25 LUFS et une crête strictement
  inférieure à −1 dBTP. La plage dynamique en LU est informative.
* **Fidélité.** Pour chaque canal sur le film entier, l’écart de niveau RMS
  admissible est de ±0,25 dB et le rapport signal/écart minimal de 25 dB.
  Ce rapport vaut 10 log₁₀ de l’énergie du master divisée par celle de la
  différence avec le décodage. Le rapport contient aussi les valeurs par plan.
* **Continuité.** Pour chaque canal, des fenêtres de 5 ms espacées de 2,5 ms
  couvrent le signal jusqu’à la dernière paire. Dès −60 dBFS RMS dans le
  master, on exige un écart de niveau maximal de 4 dB et un rapport
  signal/écart d’au moins 5 dB. Une perte d’au moins 12 dB produit le
  signalement supplémentaire `hole`. Il indique une forte baisse locale,
  également possible en cas de retard. Sous le seuil d’activité, une sortie
  au-dessus de −54 dBFS RMS est signalée comme apparition de son.
* **Synchronisation.** Sur 250 ms toutes les 125 ms et à cheval sur chacune
  des 21 coupes, le script cherche le maximum du produit scalaire stéréo
  normalisé dans ±2 048 paires (±42,67 ms), à longueur constante. Les fenêtres
  sous −60 dBFS RMS sont exclues de cette recherche. Un gain de similarité
  supérieur à 0,003 pour un déplacement de plus de deux paires signale un
  décalage probable (`sync`). Une similarité à zéro inférieure à 0,98
  signale une différence de contenu (`correlation`). Une coupure peut produire
  ce second constat sans déplacement mesurable.

Ces seuils de comparaison complémentaires visent ce mix et cet encodage
à 320 kbit/s. Ils laissent de la marge aux pertes de l’AAC. Sur le témoin,
la pire fenêtre active de 5 ms a un rapport signal/écart de 10,67 dB et
l’écart absolu de niveau reste sous 0,65 dB. Le rapport signal/écart global
vaut 37,28 et 38,84 dB. La similarité à zéro minimale vaut 0,99808.
Les silences, les signaux périodiques et les perturbations très brèves ou
faibles peuvent rendre une mesure de retard ambiguë. La recherche de retard
ne date pas précisément les défauts au-delà de sa plage. Le rapport de
différence mesure une erreur de signal, sans quantifier la qualité perçue.

## Essai à blanc indépendant du film

```bash
"$P" -B -m unittest -v test_audioqa
"$P" -B rehearsal.py "$M" --report nouvel-essai.json
```

Les 13 tests contrôlent la cohérence du mix avec l’édition, les horloges, l’amorçage, la
fin du programme, la corrélation directe comparée à la FFT, la polarité
et la permutation des canaux. Le second script réencode uniquement le
master fourni et trois variantes volontairement dégradées dans des fichiers
audio temporaires. Il les supprime à la fin. `rehearsal.json` consigne
l’essai local. Le témoin intact doit aussi reproduire les 5 945 paquets AAC
de référence avec la version de FFmpeg indiquée. Les quatre flux conservent leurs horodatages et passent le
contrôle de niveau global à −16,0 LUFS et −2,9 dBTP.

| Entrée de l’encodeur | Observation sur l’AAC décodé | Décision son |
|---|---|---|
| Master intact | Meilleur retard nul dans les 1 034 fenêtres actives | Conforme aux seuils |
| Retard global d’une image | +2 000 paires à la coupe de `getup` | Refus |
| Retard de 5 ms pendant 0,5 s autour de `getup` | +240 paires à la coupe, 6 fenêtres concernées | Refus |
| Coupure de 20 ms à droite dans `rolling` | Première forte baisse à la paire 3 302 040 pour un défaut à 3 302 000 | Refus |

Le succès de cet essai atteste la détection des défauts introduits. Seule
la commande sur le MP4 complet produit un rapport de contrôle du film.
