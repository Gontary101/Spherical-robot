# Mk3 · Départs d’alimentation des quatre RS04

**Conserver la limite de calcul de 20 A par départ.** Les trois redressements examinés dépassent cette valeur. Le cuivre du câble chauffe peu pendant l’impulsion, mais les caractéristiques disponibles ne permettent pas de lever la réserve sur les contacts et le variateur. La nouvelle loi de limitation est destinée aux prochains essais de simulation.

## Provenance des limites

- **Connecteur.** Dans `wiring.py`, les 20 A figuraient dans la colonne de demande de pointe depuis la révision initiale. Le [catalogue AMASS XT, pages 13 et 14](https://www.china-amass.com/public/upload/20260207/7fa24f5a6f35ec66c7a115c07a34ab06.pdf) indique aussi **20 A MAX** pour la puissance sur XT30(2+2) et XT30U(2+2) côté câble, en 16 AWG, et sur les variantes de carte PB et PW. Le catalogue précise Δ < 85 °C, une température de fonctionnement de −20 à +120 °C et 100 cycles de connexion. Il ne présente aucune courbe de surcharge brève pour ces contacts. Identifier les deux références livrées avec le RS04 et vérifier la terminaison du fil 14 AWG prévu. Une compatibilité mécanique ou thermique avec ce diamètre reste à établir. Empreinte SHA-256 du catalogue consulté · `763e2058896f87fb8839ebfa82917bb04ab7421d2a320190fbaf9aef66ab8699`.
- **Câble.** Le modèle prévoit 0,35 m par conducteur de roue et 0,45 m par conducteur de bras, cuivre 14 AWG, 8,3 mΩ/m à 20 °C. Les 28 A de `wiring.AMP` et le multiplicateur de pointe 2,2 sont des estimations du projet pour le fil. Vérifier le déclassement en faisceau, les isolants et le montage réel. À 80 °C, la boucle la plus longue perdrait environ 0,185 V à 20 A hors contacts.
- **Protection.** Chaque pack possède un [Littelfuse 4998060.M-M6](https://www.littelfuse.com/products/fuses-overcurrent-protection/fuses/automotive-fuses/bolt-down-fuses/midi/midi-70v/4998060-m-m6) de 60 A sous 70 V CC, pouvoir de coupure 2 500 A à 70 V CC, I²t typique 6 800 A²s. La table de câblage attribue la protection individuelle aux électroniques des moteurs sans préciser leur loi de coupure. Comme les packs alimentent un bus commun, un seul départ peut dépasser 20 A sans approcher le calibre des fusibles. Obtenir les courbes temps-courant, l’énergie de coupure et la coordination avec le BMS, les fils et les contacts pour les défauts réels.
- **Actionneur.** Les 90 A de crête et 27 A nominaux de `spec.RS04` concernent les phases moteur. Avec le modèle du projet, 100 N·m donnent 67,34 A de crête de phase. Relever séparément le courant continu d’entrée et le courant des phases. La référence du fournisseur, Seeed Studio 100049824, ne suffit pas à démontrer une protection d’entrée à 20 A.

## Redressements simulés

Les courants de décharge sont estimés comme dans [POWER.md](POWER.md), avec deux batteries à 41,6 V à vide. Les relevés de simulation espacés de 2 ms donnent des durées discrètes. Le tableau distingue le maximum instantané, la durée de la plus longue excursion continue sur un départ et la plus forte intégrale Σ I² Δt sur une seule excursion. Le maximum thermique et la pointe de courant peuvent se produire à des instants différents.

| Départ du redressement | Roue G max. | Roue D max. | Durée max. > 20 A | I²t max. sur une excursion | Courant efficace maximal d’une roue sur 8 s |
|---|---:|---:|---:|---:|---:|
| 99° | 24,97 A | 26,60 A | 8 ms | 4,67 A²s | 1,58 A |
| 100° | 25,33 A | 27,43 A | 6 ms | 3,91 A²s | 1,52 A |
| 101° | 26,13 A | 28,08 A | 6 ms | 3,91 A²s | 1,56 A |

Avec partage égal, un fusible de pack voit au plus 28,06 A. Son I²t cumulé uniquement pendant les pas où une branche dépasse 20 A atteint 9,38 A²s au maximum. Le I²t typique du fusible ne sert pas de critère d’acceptation du connecteur.

Le modèle adiabatique du cuivre uniforme utilise 8 960 kg/m³, 385 J/(kg·K), 0,00393 K⁻¹ et les résistances linéiques du projet. Au départ de 80 °C, 4,67 A²s ajoutent environ 0,007 K dans un 14 AWG de 2,08 mm² ou 0,017 K dans un 16 AWG de 1,31 mm². Ce calcul exclut les résistances localisées, les soudures, les brins endommagés et la température accumulée lors des répétitions. Pour conserver les manœuvres, qualifier le circuit complet avec les impulsions réelles, leurs répétitions, la dispersion des contacts et les erreurs de mesure. Une autre solution consisterait à modifier le départ et sa protection puis à revérifier l’implantation.

## Enveloppe proposée pour la prochaine campagne

`branch_power.envelope` renvoie un facteur commun *s* entre 0 et 1 pour les quatre couples demandés. Pour chaque axe de couple *T*, prendre une borne *w* de la vitesse angulaire absolue jusqu’à la fin de la commande, délai compris. Le terme moteur vaut *P* = 0,24 (*sT* / 2,1)² + *s* |*T*| *w*. Cette enveloppe compte la puissance mécanique en valeur absolue dans les deux sens.

1. Exiger au moins 34,5 V aux bornes des variateurs sous charge. Par axe, limiter *P* + 3 W + pertes supplémentaires à 20 A × 34,5 V. À pertes supplémentaires nulles, il reste 687 W par axe. Le plafond de couple électrique à 1 rad/s est alors de 103,54 N·m.
2. En incluant une seule fois les 76,11 W d’auxiliaires et toutes les pertes, limiter la somme à 2 300 W à deux packs et 1 725 W à un seul. Ces valeurs appliquent 80/1,20 A ou 60/1,20 A à la tension minimale. Garder les limites de 120 ou 80 N·m selon le mode. Appliquer en plus la loi couple-vitesse de `spec.torque_limit` dans le simulateur.
3. Déterminer les réserves de pertes et d’incertitude avant tout usage matériel. Mesurer la tension après le faisceau et surveiller courant, température et défauts par axe. Traiter séparément freinage, régénération et perte d’une batterie. Refaire les essais de stabilité, de freinage et de contact avec le sol après toute modification des couples.

Sur les traces figées à deux packs, en prenant les vitesses aux extrémités des pas et zéro perte supplémentaire, cette loi modifierait 12, 12 et 13 pas à 99°, 100° et 101°. Les facteurs minimaux seraient respectivement 0,774, 0,751 et 0,741. Aucun des 26 000 pas de roulage ni des 16 607 pas de la montée 33001 ne change. Il reste à simuler les trajectoires obtenues sous limitation.

## Huit extraits de trajet

Les 2 922 échantillons des intervalles retenus comportent des couples arrondis à 0,1 N·m et les poses à 60 Hz. `audit_route_power.py` calcule l’angle de chaque roue et de chaque bras par rapport à la caisse, inverse le signe du bras arrière et estime la vitesse sur les deux intervalles voisins. Le calcul retient le plus grand travail positif par unité de temps et ajoute les pertes cuivre et les auxiliaires. Deux packs à faible charge sont supposés. Des impulsions de 6 à 8 ms peuvent passer entièrement entre deux relevés.

| Extrait | Échantillons | Départ le plus chargé | Pointe estimée | Demande totale max. |
|---|---:|---|---:|---:|
| Place | 390 | Bras avant | 1,89 A | 184 W |
| Traversée | 480 | Bras avant | 2,50 A | 273 W |
| Bordure abaissée | 240 | Roue gauche | 1,72 A | 190 W |
| Piétons | 420 | Bras avant | 1,39 A | 137 W |
| Capteurs | 300 | Roue droite | 2,56 A | 249 W |
| Terrasse | 360 | Roue droite | 3,17 A | 276 W |
| Bibliothèque | 372 | Bras avant | 2,85 A | 206 W |
| Marché, prise initiale | 360 | Roue gauche | 2,46 A | 287 W |

Les résultats concernent les huit fenêtres de `selection.json`. La variante avec guide et le reste de la tournée en sont exclus. Les réserves sur la mission source restent valables.

## Reproduction

Utiliser les commandes de [POWER.md](POWER.md) pour les traces à 500 Hz. Les sorties JSON donnent maintenant aussi les intégrales, les durées et les facteurs de limitation. Pour les extraits, conserver le sous-dossier `rec/` à côté du manifeste. L’audit contrôle les empreintes des fichiers avant calcul.

```sh
python mk3/cad/test_branch_power.py -v
python mk3/cad/audit_route_power.py chemin/vers/selection.json
```
