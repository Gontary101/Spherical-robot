# Mk3 · Puissance demandée et limites du bus

**La pointe de calcul à deux packs dépasse deux limites.** Le contrôle de conception la refuse à faible charge. Les manœuvres simulées ont des profils différents. Les résultats ci-dessous concernent des enregistrements logiciels. La puissance effectivement disponible à la roue reste à mesurer.

## Modèle de décharge

La révision `b30959c` calcule le courant à 46,8 V à vide et le réutilise pour estimer la tension à 41,6 V. Cette approximation sous-estime le courant lorsque la puissance demandée reste constante. Le correctif dans `supply.py` conserve les hypothèses de résistance du projet et recalcule chaque point de fonctionnement.

- Pour *n* packs identiques en parallèle, *R* = (13 × 0,022 / 3 + 0,035) / *n* Ω. Avec une tension à vide *U* et une demande *P*, la solution stable est *V* = (*U* + √(*U*² − 4*RP*)) / 2 et *I* = *P* / *V*. Un discriminant négatif entraîne un rejet.
- Le plafond global vaut *I*ₘₐₓ (*U* − *RI*ₘₐₓ). Le calcul borne le courant par le sommet de la parabole, la tension minimale de 30 × 1,15 = 34,5 V et les limites ci-dessous. Le courant de calcul du contacteur inclut par prudence les auxiliaires, même ceux raccordés en amont. La réserve est la différence entre le plafond et la demande intégrale.
- Par pack, le BMS admet 60 A avec un facteur 1,50 à deux packs ou 1,20 à un seul. Chaque cellule admet 25 A avec un facteur 1,50. Le connecteur SBS50 est donné pour 50 A. Le contacteur SW60B et le câble principal sont vérifiés respectivement à 80/1,20 et 110/1,20 A. Les bornes WAGO restent vérifiées à 41/1,50 A pour la demande moyenne. Leur tenue aux impulsions doit être mesurée séparément.
- Chaque départ moteur dispose d'une enveloppe de pointe de 20 A dans `wiring.py`. Cette allocation correspond au maximum publié pour les connecteurs AMASS XT30(2+2). Voir les [données fabricant, la durée des impulsions et les huit extraits de trajet](BRANCH.md). Les calculs incluent 76,11 W d'auxiliaires, dont 3 W par driver et un Orin réglé à 15 W.

| Cas à 41,6 V à vide | Demande | Plafond global | Réserve | Bus chargé | Courant total | Départ le plus chargé |
|---|---:|---:|---:|---:|---:|---:|
| 2 packs, 2 × 120 et 2 × 80 N·m | 2 580,06 W | 2 483,70 W | −96,35 W | 37,06 V | 69,61 A | 24,46 A |
| 1 pack, 4 × 80 N·m | 1 629,31 W | 1 754,17 W | +124,86 W | 35,64 V | 45,71 A | 12,10 A |

À deux packs, 80/69,61 = 1,149 contre 1,20 requis. À 46,8 V à vide, cette même demande tire 60,17 A. Les limites s'appliquent à la demande entière, sans écrêtage. Les moyennes de montée à 715,10 W conduisent à 17,68 A sur deux packs et 18,23 A sur un seul. Le calcul thermique simplifié à un pack atteint 61,1 °C à 40 °C ambiants avec une évacuation supposée de 40 % des pertes. Un cycle variable requiert l'intégrale des pertes en courant au carré.

## Relecture des manœuvres

`audit_power.py` utilise les couples appliqués, la plus grande puissance mécanique positive entre début et fin de chaque pas pour chaque axe et les pertes cuivre 1,5 × 0,16 × (couple / 2,1)². Aucun freinage ne réduit la demande. Les vitesses initiales alimentent le contrôle couple-vitesse de `spec.py` à la tension recalculée. L'énergie originale des traces de roulage et de montée est vérifiée avec les vitesses finales. Les traces de redressement ne contiennent que les vitesses initiales. Le dernier pas utilise uniquement cette mesure. Aucun enregistrement ne borne les pics entre échantillons.

| Simulation, préfixe SHA-256 du fichier | Demande max. | Réserve globale à deux packs | Départ max. | Pas de 2 ms au-delà de 20 A |
|---|---:|---:|---:|---:|
| Roulage, `235fdd16b0fe` | 115,85 W | +2 367,85 W | 0,59 A | 0 |
| Relevé avant redressement, `56e908ed2156` | 85,86 W | +2 397,85 W | 0,19 A | 0 |
| Redressement 99°, `9261c55dd23f` | 2 026,43 W | +457,28 W | 26,60 A | 9 |
| Redressement 100°, `653921157b63` | 2 079,91 W | +403,79 W | 27,43 A | 8 |
| Redressement 101°, `9a25b1696b04` | 2 129,62 W | +354,09 W | 28,08 A | 8 |
| Sept marches, crest35 B 33001, `d5f31a9dd61a` | 1 118,47 W | +1 365,23 W | 14,92 A | 0 |

À deux packs, aucun de ces pas ne dépasse la limite de couple calculée. Les trois redressements dépassent l'enveloppe des départs moteur. À un pack, ces trois cas dépassent aussi le plafond global. La montée 33001 dépasse la limite de 80 N·m pendant cinq pas malgré une réserve globale positive.

L'archive `GYRA-crest35-campagnes.zip` (`ae2394b34251`) contient 1 861 résultats par hôte, y compris les refus. Avec les auxiliaires, les pointes des résumés atteignent 1 347,43 W sur B (guided 33858) et 1 306,75 W sur C (history 33882). Leurs réserves globales à deux packs valent 1 136,27 et 1 176,96 W. Les résumés utilisent les vitesses finales et ne permettent pas de contrôler les départs moteur. Ces campagnes couvrent plusieurs modèles antérieurs. Elles ne valident ni la nouvelle masse ni la tournée complète.

## Reproduction et suite

Depuis la racine, dans l'environnement CAO, exécuter les tests puis le contrôle. Les dix tests vérifient entre autres que le cas extrême reste refusé. `calc_body.py` signale les deux défauts électriques et sort en échec. Aucun pilotage réel ou simulé n'est modifié.

```sh
python mk3/cad/test_supply.py -v
python mk3/cad/calc_body.py
```

Pour la relecture, placer dans `proof` le chemin de `mk3/autonomy/tools` de la révision `b30959c`. Les autres fichiers proviennent des archives des prises concernées. L'audit imprime une ligne JSON par trace ou hôte. Il retourne 1 lorsqu'une limite contrôlée est dépassée.

```sh
python mk3/cad/audit_power.py "$proof/rolling/proof/raw.npz" "$proof/getup/proof/survey.npz" "$proof/getup/proof/recovery.npz"
python mk3/cad/audit_power.py --packs 1 "$proof/getup/proof/recovery.npz"
python mk3/cad/audit_power.py GYRA-crest35-campagnes.zip
```

Avant autorisation, mesurer simultanément tension, courant par pack et par axe, durée des impulsions et échauffement des contacts. Inclure les pertes des variateurs, la dispersion de charge, les résistances à froid et à chaud, le vieillissement et les seuils de coupure du BMS. Vérifier séparément la récupération au freinage. Une limitation de puissance ou de couple exigera une nouvelle simulation complète des manœuvres et de leur stabilité.
