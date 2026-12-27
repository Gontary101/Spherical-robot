# GYRA Mk3 · La tournée D41

Le fichier autonome `GYRA-Tournee.html` permet d’explorer une simulation continue de 1 370,4 secondes. Le film utilise d’autres prises. Les 20 objectifs sont atteints et le contrôle de qualification reste en échec à cause des deux impacts du ballon sur la coque.

## Lire la tournée

Ouvrir le HTML dans un navigateur récent qui autorise les scripts locaux, Web Crypto et DecompressionStream. Aucun autre fichier, serveur, modèle ni accès réseau n’est requis pour la lecture. Un aperçu statique intégré à une messagerie peut empêcher le lancement des scripts.

- Le bouton de lecture démarre à ×16. Le menu règle la vitesse de ×0,05 à ×64. Cliquer sur les profils de vitesse longitudinale et de tangage déplace le curseur.
- Déplacer la carte par glissement, agrandir avec la molette ou deux doigts, puis utiliser le cadre pour retrouver la vue d’ensemble. La cible suit le robot.
- Les couches permettent de masquer le relief, les noms, la suite du trajet enregistré et les chemins proposés. Un lieu nommé renvoie à la première étape associée. Le volet Étapes distingue les passages répétés.
- Événements présente l’heure de déclenchement de chaque scène. Si la présence d’un objet change après le déclenchement, la sélection positionne la carte sur le premier état correspondant. Le décalage est écrit dans la ligne.
- Ballon permet de parcourir les états acceptés du témoin D41b entre 478,102 et 480,322 s. Le bouton de reprise à ×0,1 arrête la lecture à la fin de cet intervalle. Cliquer sur la courbe d’altitude ou choisir un contact pour l’examiner.

## Reproduire le HTML

Les fichiers à versionner sont `build.py`, `index.html`, `style.css`, `reader.js`, `check.py` et cette notice. Le HTML complet, les archives, les données compactes et les résultats de test sont des fichiers séparés. Le gabarit `index.html` ne fonctionne pas isolément.

Préparer un dossier de preuves contenant les fichiers originaux `GYRA-Tournee.zip` et `GYRA-Tournee.json.xz`. Préparer un dossier de traces compactes contenant `d41.json`, `prior.json.gz` et `paths.json.gz`. Pour les recréer à partir des preuves, suivre les sections de `LIRE.md` dans le ZIP qui décrivent `bilan.sh` puis « Extraction pour une carte de lecture ». L’extraction exige l’environnement numérique d’origine pour retrouver les empreintes épinglées.

Depuis ce dossier, sous Python 3.11 ou plus récent, la bibliothèque standard suffit à la construction. Le premier appel vérifie les entrées sans écrire de page. Le second refait ces contrôles et écrit la page au chemin demandé.

```bash
python build.py /chemin/vers/carte /chemin/vers/preuves
python build.py /chemin/vers/carte /chemin/vers/preuves /chemin/vers/GYRA-Tournee.html
```

Le constructeur vérifie SHA-256 pour les deux archives, la trace décompressée et les trois entrées du manifeste `compact.sha256`. Il vérifie les 20 étapes, les 7 événements, les contacts, les métriques et les 787 200 cellules de chaque couche. Il compare les 13 705 poses, les positions planes ou absences des onze acteurs et les 6 725 propositions retenues aux données complètes. Le lecteur de sections JSON n’accepte que le format exact de la trace épinglée. Les quatre blocs compressés du HTML sont contrôlés de nouveau à l’ouverture. Ces empreintes internes détectent des altérations de données mais ne signent pas le programme. Comparer le SHA-256 du HTML avec une empreinte indépendante si l’origine du fichier est incertaine. Les versions de Python et de zlib peuvent changer les octets gzip produits à données constantes.

## Interpréter le calcul

La carte en vue verticale s’appuie sur la grille initiale de 10 cm en coordonnées locales, +X à droite, +Y en haut. Les 57 600 cellules sentinelles à −1 m restent hachurées. Les teintes et courbes de niveau schématisent le relief. Les empreintes de certains objets fixes proviennent de la géométrie physique. Les volumes en surplomb et le mobilier dynamique sont omis pour la lisibilité, sauf la porte et le ballon. Les symboles agrandis ne permettent pas de mesurer des jeux mécaniques. La carte et les piétons ne constituent pas une observation par capteur.

Le temps pilote une interpolation linéaire entre les poses compactes à environ 10 Hz. Le cap suit le plus court arc angulaire. Les premières et dernières poses sont conservées aux bords de la simulation. Les entrées ou sorties d’acteurs sont discrètes. Le chemin en tirets verts correspond à une proposition sur deux, pendant au maximum 0,5 s. Le trait clair représente la suite du déplacement effectivement enregistré. Les profils ne reproduisent pas tous les maxima observés à haute fréquence. L’écart d’arrivée est mesuré pendant le contrôle à 1 370,3 s et ne prouve aucune connexion au chargeur.

La sphère de 430 g est centrée à 110,02 mm le long de l’axe Z local par rapport à l’origine du corps. Le constructeur tourne ce décalage par le quaternion de chaque pose et contrôle les quatre centres calculés au premier pas actif. L’heure de la ligne désigne la borne initiale de l’épisode, avant ce premier pas. Sur les 1 265 états du témoin passif D41b, 1 111 quaternions et positions concordent avec la trace dense D41 à 500 Hz à la précision sauvegardée. La trajectoire détaillée ne relie pas la position de repos à celle du lancer. Les intégrales normales couvrent tous les pas actifs. Le second impact vaut 2,104 N·s sur ces pas et 2,079 N·s lorsque seuls les pas avec indentation sont retenus.

## Vérification de l’interface

Utiliser un environnement local qui possède Playwright pour Python et Chromium. Le test démarre un navigateur sans interface visible et lui fournit les octets du document en mémoire sur une origine localhost, dans un contexte hors ligne. Il n’ouvre aucun port, ne fait aucune requête réseau et signale tout chargement supplémentaire de la page. Cet essai ne mesure pas les restrictions propres à l’ouverture directe de fichiers sur chaque plateforme.

```bash
python check.py /chemin/vers/GYRA-Tournee.html /chemin/vers/carte --shots captures > controle.json
```

Le paramètre facultatif `--chromium` indique l’exécutable si nécessaire. Sur ordinateur et mobile simulé, le test visite toutes les étapes et tous les événements, examine les pixels des marqueurs, vérifie le changement d’angle de la porte, les quatre contacts, le zoom, le suivi, la lecture, les couches et les limites. Il contrôle plusieurs dimensions supplémentaires et rejette un bloc volontairement corrompu en mémoire. Les captures permettent une inspection visuelle indépendante.
