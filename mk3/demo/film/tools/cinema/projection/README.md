# Gravité · Lecteur local

Le lecteur accompagne le MP4 et ne le contient pas. Il fonctionne sans serveur, sans téléchargement de ressources et sans connexion internet. La page affiche les repères exacts du montage, les images de présentation et une note de contexte par plan. La sélection manuelle d’un fichier reste locale.

## Éditions

| Programme | MP4 voisin attendu | Plans | Chapitres | Images à 24 i/s |
| --- | --- | ---: | ---: | ---: |
| Gravité | GYRA-Mk3-Gravite.mp4 | 22 | 7 | 3 043 |
| Atelier | GYRA-Atelier.mp4 | 8 | 2 | 727 |

L’extrait Atelier se termine après le déploiement. La fin de la conception à l’indice 607 marque le début de ce deuxième chapitre. Les deux éditions ont les mêmes repères sur leur intervalle commun. La page ne découpe pas le MP4 et ne produit aucun son supplémentaire.

Pour regarder le film, placer le MP4 et son HTML dans un même dossier, puis ouvrir le HTML dans un navigateur récent compatible H.264. Si une règle de sécurité empêche la lecture du fichier voisin, utiliser « Ouvrir le MP4 ». Si la page entière est bloquée, ouvrir le fichier avec un navigateur qui autorise les documents HTML locaux. Le lecteur garde la vidéo en pause au démarrage. L’action MP4 permet d’enregistrer le film séparément lorsque le navigateur l’autorise.

## Sous-titres descriptifs

La lecture démarre sans sous-titres. Touchez ou ouvrez le bouton **CC** pour choisir « Français », « English » ou « Sans sous-titres ». La touche **S** parcourt ces trois réglages. La langue choisie apparaît sur le bouton. Une bande réservée sous l’image affiche le texte, y compris en plein écran. Elle garde les légendes du film, les compteurs et le robot visibles. Elle disparaît quand les sous-titres sont désactivés.

Les deux pistes sont intégrées au HTML. Il n’y a aucun fichier de sous-titres à installer pour ce lecteur. Le MP4 téléchargé reste inchangé.

## Construction

Les dix fichiers sources sont le présent document, build.py, index.html, style.css, player.js, poster.css, poster.js, notices.json et les deux tests fixture.py et check.py. Les fichiers de données originaux restent séparés. En cas d’intégration dans le dépôt, ne pas versionner les pages produites, les captures ni la mire.

Le constructeur utilise la bibliothèque standard de Python 3.11 ou plus récent. Désigner le répertoire des sources de cinéma, le journal du montage sonore et le dossier de planches et de reçus, puis choisir une nouvelle destination HTML pour chaque édition. Les deux appels finaux ci-dessous refusent les planches absentes.

```bash
cinema=/chemin/vers/mk3/demo/film/tools/cinema
journal=/chemin/vers/GYRA-Gravite-Master.json
sheets=/chemin/vers/segments
python build.py "$cinema" "$journal" "$sheets" Gravite.html --poster > gravite-build.json
python build.py "$cinema" "$journal" "$sheets" Atelier.html --atelier --poster > atelier-build.json
```

L’option `--poster` affiche une vue du déploiement avant la lecture. Cette affiche se retire sur le premier lancement ou déplacement dans la vidéo. Sans cette option, le lecteur présente directement la première image du fondu d’ouverture, presque noire. Les deux modes gardent le même MP4, la même horloge et la même première image au lancement.

Pour une affiche haute définition, utiliser le JPEG de la prise d’atelier
à l’image 87 du déploiement. La version intégrale attend 3 840 × 2 160
et la version Atelier 1 920 × 1 080. Le lecteur conserve l’image dans
la page HTML. La vidéo reste en 1 920 × 1 080 dans les deux cas.

~~~sh
cover=/chemin/vers/GYRA-4K-Ouverture.jpg
h=$(sha256sum "$cover" | cut -d' ' -f1)
python build.py "$cinema" "$journal" "$sheets" GYRA-Mk3-Gravite.html \
  --poster --cover "$cover" --cover-sha256 "$h" > gravite-build.json
~~~

Le fichier doit être en RVB, orienté à l’endroit. Le programme contrôle
son format et son empreinte puis restitue cette empreinte dans le rapport
de construction. Cette option demande Pillow.

L’option `--draft` autorise des paires de fichiers absentes pour vérifier la mise en page avant la fin des rendus. Dans ce cas, les plans sans image portent leur numéro et la page signale sa préparation. Une paire incomplète ou incohérente reste bloquante. Relancer la construction sans cette option pour la diffusion.

Le constructeur vérifie les empreintes de `edition.json`, `deliver.py`, `CREDITS.txt` et du journal. Les contrôles de `deliver.timing` fixent les images de début et les longueurs des plans. Le programme appelle `deliver.compare` pour chaque reçu disponible, vérifie les empreintes des planches JPEG et les cinq indices d’aperçu. Les planches sont intégrées octet pour octet. La carte d’un plan montre une seule des cinq vues. Au survol du curseur, la vue la plus proche parmi ces cinq images accompagne le temps pointé.

Les deux fichiers approuvés `subtitles/tracks/GYRA-Mk3-Gravite.fr.vtt` et `subtitles/tracks/GYRA-Mk3-Gravite.en.vtt` doivent être présents dans le dossier cinéma, y compris en mode brouillon. Le constructeur vérifie leur SHA-256, rétablit les indices d’image à partir des millisecondes et vérifie que les langues suivent les mêmes repères et respectent les coupes. Il conserve les textes et les retours à la ligne des 33 entrées de chaque piste pour Gravité, ou des 9 premières pour Atelier.

Le fichier HTML ne certifie pas le MP4. Il vérifie seulement les dimensions et la durée transmises au navigateur, à une demi-image près. Les procédures de production et de contrôle audiovisuel du montage restent nécessaires. Le lecteur ne lit aucun enregistrement de capteur en direct. Les notices s’appuient sur les légendes de `words.py`, les prises identifiées par `edition.json` et les limites décrites dans `mk3/handoff/film_edition.md`.

## Commandes

Le compteur indique minutes, secondes et indice de l’image dans la seconde, de 00 à 23. Le toucher permet d’afficher un numéro absolu à partir de 1. La sélection d’un chapitre, d’un plan ou d’une position utilise l’indice entier du montage. Un déplacement d’une image met toujours la lecture en pause. Le temps de recherche vise le premier quart de l’intervalle de présentation de l’image demandée pour éviter les ambiguïtés aux frontières.

Le bouton Carnet masque ou rappelle la liste et les notices. La barre d’espace commande la lecture hors des boutons, et K la commande depuis le clavier. Les flèches gauche et droite changent d’image. Maintenir Maj pour changer de plan, ou Alt pour changer de chapitre. M coupe le son, F commande le plein écran et C le carnet. Le bouton d’aide contient les crédits et les conditions des essais. Si l’appareil ne permet pas le plein écran du lecteur, le lecteur occupe la fenêtre disponible pour préserver les commandes et les sous-titres.

## Vérification hors ligne

Les commandes ci-dessous supposent FFmpeg avec libx264 et drawtext, Playwright pour Python et un exécutable Chromium local. Le répertoire désigné par `TMPDIR` doit permettre la création de fichiers temporaires. La mire est silencieuse. Les douze carrés encodent en binaire l’indice de chaque image à partir de zéro, du bit faible à gauche au bit fort à droite. Le script les lit dans les pixels effectivement décodés et compare aussi l’heure de présentation du navigateur.

```bash
python fixture.py mire.mp4
python check.py Gravite.html mire.mp4 --shots controles > controle.json
```

Pour tester Atelier, générer une nouvelle mire avec `python fixture.py mire-atelier.mp4 --atelier` et donner à `check.py` le HTML de cet extrait ainsi que la mire courte.

Le contexte Chromium est hors ligne. Le test fournit les octets du document à une adresse locale interceptée en mémoire, sans ouvrir de port. L’ordinateur simulé reçoit le MP4 voisin. L’émulation tactile vérifie la sélection manuelle après les cas « fichier absent » et « fichier illisible ». Le test visite les débuts et fins des plans, les chapitres, les commandes clavier et tactiles, le carnet et le plein écran. Avec la mire, il vérifie aussi la lecture à ×0,5 et ×1,5, la cible du lien MP4, puis le SHA-256 d’une copie téléchargée du fichier sélectionné localement. Un téléchargement direct de l’origine fictive est extérieur aux réponses interceptées dans ce contexte hors ligne. L’option `--quick` omet ce dernier contrôle. L’option `--chromium` permet d’indiquer un navigateur local différent.

Le test vérifie aussi le réglage initial sans texte, la touche S, le sélecteur bilingue et la bascule en plein écran. Il vérifie les textes aux quatre indices autour des deux extrémités de chaque entrée en appelant la fonction d’affichage, ainsi que l’espace entre la vidéo, le texte et les commandes sur plusieurs formats d’écran. Des déplacements réels dans le média contrôlent le premier sous-titre et une entrée proche de la fin.

L’option `--real` utilise le sélecteur de fichiers local pour le MP4 de production dans les deux configurations. Par défaut, la vidéo reste en pause, sans copie du téléchargement et sans extraction de son. Pour tester aussi le clic sur l’affiche, ajouter `--muted-start`. Le navigateur et la vidéo sont alors muets. Le test vérifie l’avancement des images, le retrait de l’affiche et l’absence de commandes superposées sur une grille de 25 points avant de mettre la vidéo en pause. Ce contrôle compare les heures de présentation du navigateur au montage, sans décoder de code binaire. Les captures sont facultatives.

```bash
python check.py Atelier.html GYRA-Atelier.mp4 --real --muted-start --shots atelier-vues > atelier-controle.json
python check.py Gravite.html GYRA-Mk3-Gravite.mp4 --real > gravite-controle.json
```

Ces essais contrôlent le lecteur. Ils ne remplacent ni les vérifications de livraison du montage, ni une lecture sur le matériel cible. En particulier, les règles de sécurité d’une prévisualisation intégrée ou d’un navigateur administré peuvent restreindre le protocole de fichier local.

## Reproduire le lecteur du master

La page du master contient déjà l’affiche 4K et les 110 vignettes du
montage. Pour contrôler le fichier livré sans recalculer la scène,
utiliser Python 3.11 ou plus récent et Pillow. Depuis le répertoire
`cinema`, avec les deux fichiers reçus placés dans `$DEST`, exécuter

```bash
python3 -B projection/rebuild.py "$DEST/GYRA-Mk3-Gravite.html" "$DEST/GYRA-Controle-film.zip"
```

Le script compare l’empreinte de l’archive à celle de la livraison puis
vérifie la page et les JPEG. Il lit le HTML comme des données, récupère
les 22 reçus et le journal sonore, puis reconstruit le lecteur dans un
dossier temporaire. Chaque octet doit correspondre. Le résultat attendu
compte 15 531 534 octets, 22 plans, 110 vignettes et 33 sous-titres par
langue. Le MP4 possède son propre contrôle dans l’archive.

La version légère du lecteur est distribuée avec son MP4 dans
`GYRA-Gravite-Projection.zip`. Elle utilise des vignettes recompressées
et le nom de la copie légère. Son fichier `SHA256SUMS` permet de vérifier
les éléments extraits.
