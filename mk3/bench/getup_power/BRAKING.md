# Freinage de service en équilibre sur les deux roues

Le banc conserve le mât haut, les bras en l’air, le robot vide et la voie réservée du banc guidé. Il conserve aussi le modèle électrique à deux packs et la table de masse b30959c. Les géométries simplifiées de contact et le contrôle de garde au sol par le maillage antérieur sont ceux de [l’étude du roulage](ROLLING.md). Les exigences du film restent en place. Aucune prise ni aucun reçu du film ne change.

## La réserve de 1,593 N

À vitesse positive, notons M la masse, R le rayon chargé, x et z les coordonnées longitudinale et verticale du centre de masse par rapport à l’axe, J l’inertie des deux roues et b le bras de levier de la résistance au roulement. En ligne droite, sur plan horizontal, à posture fixe et sans glissement, le bilan du moment autour du contact fournit

    H = M (R + z) + J/R
    Q = M g (x − b) − H a

Q s’annule à l’équilibre recherché. Pour une accélération donnée, on évalue Q avec le décalage maximal des bras autorisé par le régulateur, de +0,76 rad en accélération et −0,76 rad en freinage autour de 1,96 rad. La réserve vaut Q/R à l’extrémité avant et −Q/R à l’extrémité arrière. Elle a l’unité d’une force perturbatrice appliquée à l’axe. Elle ne renseigne directement ni sur le courant admissible ni sur l’adhérence.

Le rayon chargé vaut 0,295 m. Le coefficient de roulement à vitesse établie vaut 3,82 mm dans le modèle. À basse vitesse, le calcul d’équilibre du pilote le multiplie par tanh(v / 0,07). La loi de contact simulée reste inchangée. Le calcul du centre de masse inclut le mât déployé. Les valeurs sont celles des deux modèles compilés.

| Bilan à +0,08 m/s², tangage nul | 35,5804 kg | 35,6860 kg |
|---|---:|---:|
| x à l’extrémité avant, mm | 7,84690 | 7,79849 |
| z, mm | −18,23841 | −17,69694 |
| J, kg·m² | 0,484306 | 0,483226 |
| M g x / R, N | 9,28445 | 9,25455 |
| −M g b / R, N | −4,51982 | −4,53323 |
| −H a / R, N | −3,11566 | −3,12783 |
| Réserve à l’axe, N | 1,64897 | 1,59348 |
| Réserve de moment, N·m | 0,48645 | 0,47008 |

Le centre de masse se déplace vers l’arrière de seulement 0,0484 mm dans cette posture. Le changement de moment du poids explique 0,0299 N de la perte de 0,0555 N. La hausse de résistance au roulement explique 0,0134 N et les termes inertiels 0,0122 N. Le test historique `test_limit_moments` attend 1,649 N et échoue sur les nouvelles inerties. Aucune tolérance n’a été modifiée. Le gouverneur optionnel de `bench/rolling/envelope.py` réserve 0,48 N·m. La commande initiale du film ne l’emploie pas. La valeur de 0,47008 N·m se situe déjà sous ce budget à l’accélération.

À elles seules, une pente montante d’environ 0,261°, une augmentation de b de 1,343 mm ou une translation du centre de masse vers l’arrière de 1,343 mm annulent la réserve nominale d’accélération à cette posture. Ces sensibilités idéales ne décrivent pas une pente praticable. Il faut mesurer les masses, leur implantation et la résistance au roulement.

## Choix de la loi de freinage

À l’extrémité arrière des bras, x vaut −7,9076 mm et z −17,7462 mm. H vaut 11,5321 kg·m. À tangage nul, le moment disponible à vitesse établie vaut 4,1056 N·m. À −0,28 m/s², la réserve passe de 2,97083 à 2,97153 N. La baisse de réserve en accélération ne se reproduit donc pas au freinage.

- La limite stationnaire à réserve nulle est de 0,3560 m/s² en valeur absolue. La formule V²/(2 A) donne alors 5,62 m depuis 2 m/s. Cette estimation suppose le passage instantané à la posture de freinage et une résistance saturée jusqu’à l’arrêt. Elle ne borne pas les transitoires.
- Avec 0,48 N·m de réserve de conception, le même calcul donne 0,3144 m/s². Lorsque le couple de roulement tend vers zéro, la limite à réserve nulle tombe à 0,2401 m/s². La décrue de décélération en fin de manœuvre est importante.
- Le plateau conserve donc A = 0,28 m/s². Seules les deux durées de transition changent. La montée H₁ vers le plateau passe de 2 s à 0,50 s et la décrue H₂ de 2 s à 1,25 s. Les variations d’accélération commandée valent 0,56 puis 0,224 m/s³. La vitesse de consigne atteint le début de la dernière rampe à 0,175 m/s.

L’intégrale du trapèze de décélération est V. L’intégrale de la vitesse de consigne est la distance idéale. Pour H₁ + H₂ inférieur à 2 V / A,

    T = V/A + (H₁ + H₂)/2
    D = V²/(2 A) + V H₁/2 + A (H₂² − H₁²)/24

À 2 m/s, T passe de 9,143 à 8,018 s et D de 9,143 à 7,658 m. La distance et le temps de stabilisation simulés diffèrent de ces intégrales. Le régulateur doit déplacer les bras, compenser le frottement et réguler le tangage. La demande à la seconde 35 est programmée. Elle ne provient pas d’une détection d’obstacle.

Les essais exploratoires sur l’asphalte isolé ont aussi évalué des rampes plus courtes et un plateau de 0,31 m/s². En accélérant trop le déplacement des bras, l’axe dépasse temporairement 2,05 m/s après la demande et les bras s’approchent de la garde de 1,15 rad. Le profil de service privilégie la réserve de moment et limite cette pointe. Les résultats retenus viennent de simulations complètes neuves, lancées au repos.

## Vérification dynamique séparée

`brake_balance.py` réintègre les efforts appliqués du dossier contrôlé et exige chaque état mesuré, chaque couple et chaque force de contact. Le calcul utilise les vitesses de sous-arbres et la matrice de masse MuJoCo, avec les inerties d’actionneurs dans l’énergie cinétique. Il compare deux évaluations indépendantes de chaque variation de quantité de mouvement. En axes monde, l’avancement est +Y et le tangage −X. C désigne le centre de masse, O la projection de l’axe au sol, P la quantité de mouvement totale et L le moment cinétique.

    ΔP_y = ∫ Σ F_y dt
    L_O = L_C + (C − O) × P
    ΔL_O = ∫ [(C − O) × M g + Σ ((r_i − O) × F_i + τ_i) − V_O × P] dt

Les couples de contact comprennent le roulement. Le dernier terme corrige le mouvement du point O. Le bilan énergétique emploie les couples commandés et la moyenne des vitesses d’arbres avant et après le pas. La différence entre travail des actionneurs et variation d’énergie mécanique regroupe pertes, énergie de contact et erreurs numériques. Ce résidu ne mesure pas une chaleur réelle. Le contrôle électrique indépendant ne crédite aucune régénération.

Le programme `brake_compare.py` vérifie les empreintes des deux références de la graine 1 et l’identité des mesures jusqu’à la demande. Pour un contrôle supplémentaire du freinage, il reprend les hypothèses du gouverneur expérimental. À chaque pas de décélération, le tangage est évalué à zéro et aux deux extrêmes d’un intervalle autour de l’estimation de bord. Son demi-angle est de 0,35° augmenté du déplacement à la vitesse angulaire estimée pendant 12 ms. La vitesse utilisée pour le roulement est le minimum de la consigne et de l’estimation moins 0,025 m/s, avec un plancher à zéro. Le contrôle demande au moins 0,48 N·m dans cette étude de sensibilité. Cette convention de calcul ne constitue pas un intervalle de confiance ni un dispositif de sécurité certifié.

La distance d’arrêt rapportée est la plus grande excursion plane du centre de l’axe depuis la demande. Le recul cumulé intègre les vitesses longitudinales négatives jusqu’à la fin des 52 s. Le temps de stabilisation est le premier instant après lequel la vitesse plane reste inférieure à 0,02 m/s sur le reste de la simulation. Il ne garantit pas l’immobilité au-delà. Les échantillons sont espacés de 2 ms.

## Reproduire sur des copies

Suivre [ROLLING.md](ROLLING.md) pour les variables d’environnement et l’essai de référence `actualise` avec la graine 1. Contrôler les versions logicielles de [INERTIA.md](INERTIA.md). Conserver les dossiers de sortie hors des sources et prendre des noms libres.

```sh
python "$banc/test_brake.py" -v
python "$banc/brake.py" "$GYRA_GUIDED_MK3" "$GYRA_CAD_TABLE" service
p=service/bench/rolling
python "$banc/brake_balance.py" actualise actualise/mesures bilan-reference.json
for graine in 1 7 42
do
  d="essai-$graine"
  mkdir "$d"
  python "$p/take.py" "$d/mesures" --seed "$graine"
  python "$p/audit.py" "$d/mesures"
  python "$p/clearance.py" "$d/mesures"
  python "$outils/cad/replay_roll_power.py" --mk3 service "$d/mesures" "$d/rejeu.json"
  python "$banc/rolling_summary.py" --plant service "$d/mesures" "$d/synthese"
  python "$banc/brake_balance.py" service "$d/mesures" "$d/bilan.json"
done
python "$banc/brake_compare.py" service actualise/mesures essai-1/mesures comparaison.json
python "$banc/brake_stress.py" service sensibilites nominal imu7 imu42 low_grip low_drag high_drag lower_limit upper_limit
python "$p/tests.py" -v
```

Le dernier contrôle historique renvoie une erreur sur la valeur de 1,649 N. Le programme des sensibilités signale aussi tout cas rejeté par les contrôles de mouvement, de rejeu ou d’alimentation. Il reprend uniquement l’asphalte de la voie. Les deux variantes IMU réduisent le frottement tangentiel à 0,5 et portent le retard configuré à 9 ms. Le cas `low_grip` conserve le retard nominal et emploie 0,3. Les quatre variantes de roulement perturbent le levier physique de la moitié ou de la totalité des 1,343 mm d’équilibre nominal en accélération, dans chaque sens, avec un pilote inchangé. Ces valeurs sont des points d’étude. Aucune dispersion de fabrication n’est connue. Les sensibilités ne bénéficient ni du contrôle de scène complet ni de la seconde intégration en boucle fermée à tension basse.
