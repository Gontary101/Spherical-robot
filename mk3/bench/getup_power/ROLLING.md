# Roulage à 2 m/s avec les inerties b30959c

Le banc conserve le parcours guidé de 52 s, les capteurs, le réglage de vitesse et les critères de contact et d’arrêt. Les deux essais emploient la nouvelle table des inerties de [l’expérience de redressement](INERTIA.md). Ils gardent les formes de contact du modèle guidé. Les profils sont distincts du gouverneur expérimental de `bench/rolling/envelope.py`.

- **Coefficients du film** · L’option `--fixed` dirige uniquement les deux lectures du modèle privé de FreeRoll et du WBC vers la source de conception du film. Le pilote reçoit les seules mesures simulées. Les contrôles d’intégrité vérifient la seule modification des deux imports et rejouent les 26 000 commandes d’origine sur les paquets du film.
- **Coefficients recalculés** · Le code de la commande d’origine lit automatiquement la nouvelle table pour les modèles physique et privé. Les paramètres de conception évoluent donc avec les masses. Seule la référence SHA-256 du modèle change dans le lanceur de cette variante.

La réserve statique de départ dépend de la distribution des masses. Le test d’origine `test_limit_moments` attend 1,649 N à vide, valeur propre à la configuration du film. Sur la nouvelle table, le bilan des moments et la projection de la matrice de masse donnent 1,59348 N. Le test de référence échoue et reste inchangé. Le calcul du bilan est dans `bench/rolling/reserve.py`. Aucune réduction d’exigence ne découle de cet écart.

## Refaire les essais

Employer la version de référence guidée b30959c et les dépendances décrites dans [INERTIA.md](INERTIA.md). Le contrôle géométrique supplémentaire demande le maillage guidé `robot.glb` et ses métadonnées `robot.json` dans le répertoire `ROBOT`. Il vérifie la garde au sol, la séparation du mât et le rayon du volume occupé sur les 24 000 pas en équilibre.

```sh
unset PYTHONPATH GYRA_MK3_MASSES
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1
export GYRA_GUIDED_MK3=/chemin/vers/guide/mk3
export GYRA_CAD_TABLE="$PWD/mass_properties.json"
export ROBOT=/chemin/vers/maillage-guide
outils=/chemin/vers/electrique/mk3
banc="$outils/bench/getup_power"
python "$banc/test_rolling.py" -v
python "$banc/rolling.py" "$GYRA_GUIDED_MK3" "$GYRA_CAD_TABLE" actualise
python "$banc/rolling.py" "$GYRA_GUIDED_MK3" "$GYRA_CAD_TABLE" constant --fixed
python actualise/bench/rolling/reserve.py reserves.json
for cas in constant actualise
do
  p="$cas/bench/rolling"
  python "$p/take.py" "$cas/mesures" --seed 1
  python "$p/audit.py" "$cas/mesures"
  python "$p/clearance.py" "$cas/mesures"
  python "$outils/cad/replay_roll_power.py" --mk3 "$cas" "$cas/mesures" "$cas/rejeu.json"
  python "$banc/rolling_summary.py" --plant actualise "$cas/mesures" "$cas/synthese"
done
```

Utiliser le modèle physique `actualise` pour recalculer la réserve mécanique dans les deux cas. Pour conserver le diagnostic d’origine, exécuter aussi `python actualise/bench/rolling/tests.py -v`. Le test de référence indiqué plus haut produit un code de sortie non nul.

## Historique condensé

Chaque ligne de `history.csv` représente dix pas consécutifs de 2 ms. Les positions, la vitesse longitudinale et les consignes sont prises au début de la fenêtre. La vitesse plane, les angles absolus, la charge de patin, le courant de chaque départ et la demande de puissance sont les maxima de la fenêtre. Les réactions normales des roues principales, la garde des patins et la tension sont les minima. Les extrema des différentes colonnes ne sont pas nécessairement simultanés. Les colonnes `driver_L_A`, `driver_R_A`, `driver_F_A` et `driver_B_A` suivent l’ordre roue gauche, roue droite, bras avant, bras arrière. Toutes les valeurs électriques de ce fichier utilisent deux batteries équilibrées à faible charge et les auxiliaires. Les résultats du contrôle C7 à 48 V en parallèle restent dans `audit.motors`.

`summary.json` conserve les empreintes des mesures, les résultats officiels de la passe dynamique, les marges statiques évaluées le long de la trajectoire et le bilan électrique. `replay_roll_power.py` relance la scène complète à la plus basse tension calculée. Il exige l’identité des 26 000 paquets, estimations, consignes, commandes, couples appliqués, positions, vitesses, contacts et efforts. Les fichiers de contrôle condensés ne remplacent pas les historiques à 500 Hz pour un nouvel audit.
