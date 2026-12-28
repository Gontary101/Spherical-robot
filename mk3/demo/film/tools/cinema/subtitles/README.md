# Gravité · Sous-titres descriptifs FR et EN

Les pistes suivent le journal du mixage 51, soit 22 plans en 7 chapitres, 3 043 images à 24 i/s et 6 086 000 échantillons par canal à 48 kHz. L’archive de visionnage fournit les pistes WebVTT et SRT, les relevés de texte horodatés et les instructions bilingues. Le film et la bande-son sont fournis séparément.

## Contrôles sur la chronologie de l’édition

- Pour les 22 plans, comparaison des chronologies du fichier de montage et du journal, y compris les caméras, les 14 sources de simulation, les vitesses, les fenêtres d’échantillons et les débuts de prise.
- Exécution du code des cartons sur les 3 043 images avec capture des chaînes de texte et un canevas miniature. Le correctif `people_words.patch` ne s’applique qu’au plan des piétons. Les empreintes de l’édition, du journal, de l’audio et des deux codes de titrage figurent dans `checks/meters.json`.
- Le plan des piétons commence à 4,75 s de la prise `round_people`. Le message « Contournement d’un piéton » dure de l’image locale 112 à 155 incluse. Le sous-titre reprend cette fenêtre. « Trajet le plus rapide » revient pour les douze dernières images, trop brièvement pour en reprendre le texte une seconde fois. Au marché, `follow_leg4` montre le suivi coopératif d’un guide. Le ballon et le redressement correspondent à des essais distincts.
- Sur la piste fermée, le compteur indique d’abord 2,0 m/s puis 0,0 m/s à partir de l’image locale 244. Sur la rampe, la valeur finale affichée de 0,47 m apparaît à l’image 160. Dans l’escalier, le cumul porte sur la prise entière. Sa valeur affichée passe de 0,51 m au début du plan à 0,89 m à l’image 191. Les trois dernières marches sont à l’image.
- Chaque piste comporte 33 entrées, une ou deux lignes de 36 caractères au plus. Les durées s’étendent de 1,832 à 5,333 secondes, avec un intervalle minimal de 84 ms. La vitesse de lecture reste inférieure à 16 caractères par seconde dans les deux langues. FFmpeg réimporte les quatre pistes avec les mêmes textes et les mêmes horaires à la milliseconde.
- Chromium a affiché les 132 sous-titres de l’essai sur mire noire, aux formats 384 × 216 et 1 280 × 720, en français et en anglais. Le bas des lettres reste dans les 17 % supérieurs de l’image. Pour le marché, les textes occupent la moitié droite. Le contrôle final des éventuels recouvrements sur les images du film reste à effectuer après livraison de la vidéo.

## Reproduire les tests

Utiliser Python 3.11 ou ultérieur et FFmpeg. Le contrôle des données utilise aussi NumPy, Pillow et GNU patch. Le test d’affichage utilise Chromium local, Playwright, Pillow et un FFmpeg avec libx264. Les valeurs de `ROOT` et `C` désignent respectivement le dossier des entrées préparées et le répertoire du programme `mk3/demo/film/tools/cinema`.

```sh
J=/workspace/GYRA-Gravite-Master.json
python -B -m unittest -v test_subtitles
python -B subtitles.py "$J" nouvelle-version
python -B evidence.py "$ROOT" "$C" "$J"
python -B browser_test.py nouvelle-version
```

Dans `cues.json`, chaque plan porte un titre français, son équivalent anglais et une liste d’entrées. Chaque entrée donne le début local à partir de zéro, la fin locale exclue, le texte français puis le texte anglais. Les arrondis en millisecondes restent à l’intérieur des intervalles.

La commande `python -B package.py` empaquette les résultats présents sous `tracks` et `checks`. Elle refuse d’écraser des archives existantes. Pour vérifier plus tard les horodatages vidéo, les chapitres et l’origine temporelle du flux audio du montage complet, utiliser la commande ci-dessous avec FFprobe. Ce contrôle des horloges ne remplace pas le visionnage du film.

```sh
python -B check_video.py "$J" /chemin/du/film.mp4
```
