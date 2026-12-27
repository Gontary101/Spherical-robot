# Redressement avec deux batteries et limite de 20 A par départ

**Prise proposée pour le film** · 100°, graine 1, latence cartographique 150 ms, profil `p60`, contrôleur `getup`. La séquence montre un lâcher préparé sur chaussée horizontale après un relevé debout. La simulation commence au repos, bras et mât repliés. Le dispositif de maintien et le transfert depuis le relevé restent hors simulation. Cette expérience ne qualifie ni une chute imprévue ni le matériel.

## Ce qui change

Pour tous les cas `p60`, la commande de rotation en vol limite chaque roue à 60 N·m dans `Aloft`. Le freinage sur sol plat intervient après 100 ms au lieu de 200 ms. Sa référence de tangage vaut 2,6 fois la vitesse filtrée, bornée à ±1,20 rad. Le même correctif est appliqué à la copie de C7 de chaque essai. Les seuils de dégagement, contacts, efforts, couple-vitesse et courant restent identiques. Le correctif ne change ni les autres prises ni les contrôleurs publiés.

Le témoin est le fichier `demo/rec/getup.json` lié au reçu de la révision guidée `b30959c`, avec empreinte commençant par `c9bd16776b06`. Les anciennes mesures de `handoff/getup.md` se rapportent à une autre simulation. Les premières variantes ont abaissé le couple à 64 N·m. La marge de dégagement déployé est restée négative à 99° avec le délai de 200 ms (−29,93 mm) puis à 101° avec le délai de 100 ms (−35,16 mm), graine 1. Ces variantes sont écartées.

| Grandeur du cas 100° | Témoin | p60 |
|---|---:|---:|
| Demande totale maximale, auxiliaires compris | 2 079,91 W | 1 110,19 W |
| Réserve sous le plafond de 2 483,70 W | 403,79 W | 1 373,51 W |
| Courant continu maximal d’un départ | 27,43 A | 15,92 A |
| Pas dépassant 20 A sur au moins un départ | 8 | 0 |
| Tension minimale en charge | 38,037 V | 39,781 V |
| Roue gauche, valeurs brute et filtrée à 100 Hz | 1 331,62 et 1 322,38 N | 1 331,62 et 1 322,38 N |
| Roue droite, valeurs brute et filtrée à 100 Hz | 1 245,09 et 1 236,66 N | 1 016,81 et 1 007,82 N |
| Marges replié et déployé | 108,07 et 97,35 mm | 108,07 et 75,62 mm |
| Passage en conduite | 6,60 s | 6,67 s |
| Début et fin du plan | 0,40 à 7,15 s | 0,47 à 7,22 s |

Le montage conserve 163 images à 24 i/s. La règle de départ reste le retour en conduite moins 6,20 s. Sur la prise proposée, l’inclinaison passe de 89,223° à 0,014° dans cette fenêtre. Les douze dernières images satisfont le critère de station debout.

## Méthode et limites

L’audit d’origine reconstruit 1 500 commandes de relevé et 4 000 commandes de mouvement depuis les paquets capteurs. Il vérifie la carte, le volume balayé, les empreintes des fichiers, le modèle C7 à 48 V et le contrat du plan. En supplément, `cad/replay_getup_power.py` réintègre les 4 000 commandes avec la tension minimale calculée de la prise, en vérifiant les vitesses, couples, positions, contacts, charges et poses enregistrés. La hauteur initiale résulte de la recherche de contact du simulateur. Chaque pas vérifie l’absence d’effort extérieur imposé. Seuls les contacts autorisés avec la chaussée sont admis. La pénétration du modèle de pneu souple ne mesure pas un jeu CAO.

Les hypothèses électriques de [POWER.md](../../cad/POWER.md) et [BRANCH.md](../../cad/BRANCH.md) s’appliquent. Deux batteries équilibrées à 41,6 V à vide alimentent le bus. Le calcul à 2 ms retient le plus grand travail positif par unité de temps aux deux extrémités de chaque pas, les pertes cuivre et les auxiliaires. Il ne crédite aucune régénération. Le contrôle complémentaire à 34,5 V prend aussi la valeur absolue de la puissance mécanique en freinage. Une modification de couple exigée par cette enveloppe suffit à refuser le cas. La commande p60 est empirique. Elle ne constitue pas un limiteur matériel de courant.

Les données `physics/forces500.npz` contiennent les temps de fin de pas (`end_s`), les efforts normaux de roues bruts et filtrés (`wheel_N`, `wheel100_N`), les efforts de patins en axes de bras (`tips_N`, total avant, total arrière, intérieur avant, intérieur arrière), les efforts de bord (`edge_N`), les angles de bras (`arm_rad`), les couples appliqués, vitesses avant et après intégration, la tension de bus et les courants de départ. L’ordre moteur est roue gauche, roue droite, bras avant, bras arrière.

La masse guidée reste celle de la table épinglée à 35,5804 kg. L’audit de cette simulation n’accorde aucune validation à une nouvelle table d’inerties ou à un gel de CAO ultérieur. Les contraintes de délai et de débit de traitement, les charges entre échantillons, le rendement des variateurs, la récupération d’énergie, le partage des batteries, la température et la protection du faisceau restent à vérifier physiquement. La carte fonctionne ici à délai imposé sans simulation de file d’attente.

## Reproduire sur une copie de travail

Utiliser Linux, GNU patch, Python 3.13.5, MuJoCo 4.2.0, NumPy 2.5.3 et SciPy 1.18.1, avec les dépendances guidées. Partir de la copie guidée `b30959c` complète avec C7, la scène et les scripts de film. Les outils électriques de cette branche s’emploient depuis une autre arborescence. Créer de nouveaux dossiers, hors des sources.

```sh
unset PYTHONPATH GYRA_MK3_MASSES
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1
export GYRA_GUIDED_MK3=/chemin/vers/guide/mk3
outil=/chemin/vers/electrique/mk3/bench/getup_power
python "$outil/test_profile.py" -v
python "$outil/prepare.py" "$GYRA_GUIDED_MK3" simulation --profile p60
python "$outil/case.py" --mk3 simulation --roll 100 --seed 1 essai
python "$outil/preflight.py" --mk3 simulation essai/run
python simulation/demo/film/tools/guided.py prepare getup essai/run publication
python simulation/demo/film/tools/guided.py audit getup publication
```

La commande de préparation de la publication régénère un reçu à partir des mesures. Les durées de calcul mesurées dépendent de la machine, ce qui peut modifier les empreintes. Pour contrôler un dossier archivé, `recheck.py` reconstruit sa copie du contrôleur et vérifie les empreintes avant les deux audits. Pour les cas complémentaires au cap tourné de 180°, préparer un second simulateur avec `--reverse`. Son manifeste diffère. L’autorisation initiale à partir des capteurs demeure obligatoire. Un refus de cette autorisation signifie que le robot reste maintenu.

Pour utiliser le reçu existant, réunir sous une **copie dédiée** de la révision guidée les trois éléments `bench/getup/braked.patch`, `autonomy/tools/getup/` avec ses preuves et `demo/rec/getup.json`. Vérifier ensuite `python mk3/demo/film/tools/guided.py audit getup mk3`. Le contrôleur, la preuve et l’enregistrement forment un ensemble indissociable.
