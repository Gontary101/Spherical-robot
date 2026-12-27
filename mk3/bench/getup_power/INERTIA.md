# Sensibilité du redressement aux inerties de la CAO b30959c

Le banc `inertia.py` produit un simulateur distinct pour la table de masse b30959c. Les prises p60 du film conservent leurs propres inerties et leur reçu. Les résultats d’un banc ne remplacent pas ceux de l’autre.

## Origine de la table

La construction b30959c comprend 1 261 pièces et 454 liaisons vissées. L’empreinte SHA-256 du cache `build.pkl`, vérifiée contre le résultat de construction de cette révision, est `da42c24fa86c9c7e16cf26e5609a7c7d45a8ffedd1f6a0dd13043af2e4db1b7b`. La reconstruction charge chaque BREP, calcule sa masse, son centre de masse et son tenseur par `mass_props`, puis les agrège par corps selon `assemble.masses` et les exporte avec `to_sim.py`. Elle comprend le mât rentré dans le corps principal et les origines propres des deux bras et des deux extrémités.

La table obtenue, `mass_properties.json`, est fournie avec les mesures. Son empreinte exacte est `15f3c9d0ed51b064f0862a77fa128e7ed0118283b7b313ed6a4f5e91f3116a30`. Une nouvelle génération de la CAO peut entraîner de très petits écarts d’arrondi. Conserver le fichier fourni pour le rejeu strict. La masse CAO de 35,686142127 kg devient 35,6860 kg après formatage XML et compilation MuJoCo, contre 35,5804 kg pour le film. La modélisation reste celle du film. En particulier, les deux roulettes arrière omnidirectionnelles se partagent la masse de l’extrémité arrière et gardent leurs inerties sphériques simplifiées.

## Séparation des signatures

`inertia.py` vérifie les empreintes des sources, de l’export et du correctif p60. Il change les deux affectations `MASSES` et `MASS` dans une copie de `sim/model.py` et contrôle le résultat contre une empreinte fixe. Seule la référence SHA-256 à ce modèle change dans la copie du constructeur de manifeste. Le code des audits, le simulateur hors table, les capteurs, les règles de refus, la commande et le modèle électrique restent identiques. Les manifestes de la version film et de la version de sensibilité diffèrent uniquement aux deux références de ce modèle. Les contrôles croisés doivent échouer.

## Reproduction

Utiliser l’environnement décrit dans [README.md](README.md) et la révision guidée b30959c d’origine. La variable `GYRA_CAD_TABLE` sert au test d’intégrité. Le simulateur lit sa propre table vérifiée.

```sh
unset PYTHONPATH GYRA_MK3_MASSES
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1
export GYRA_GUIDED_MK3=/chemin/vers/guide/mk3
export GYRA_CAD_TABLE="$PWD/mass_properties.json"
outil=/chemin/vers/electrique/mk3/bench/getup_power
python "$outil/test_inertia.py" -v
python "$outil/inertia.py" "$GYRA_GUIDED_MK3" "$GYRA_CAD_TABLE" simulateur
python simulateur/bench/getup/tests.py -v
python "$outil/case.py" --mk3 simulateur --roll 100 --seed 1 --lag-ms 150 essai
```

Le relevé debout et le mouvement sont simulés à nouveau en boucle fermée. Les 1 500 commandes du relevé et les 4 000 commandes du mouvement sont reconstruites depuis les capteurs du nouveau modèle. Une seconde intégration vérifie les états, contacts et efforts sous la tension minimale calculée. Les empreintes des paquets et les temps CPU de ce nouvel essai lui sont propres. La qualification des délais réels, la validité des matériaux, le gel de fabrication et les essais physiques restent séparés de cette étude.
