# Mk3 · Enveloppe électrique à faible charge

**Le dimensionnement maximal reste refusé.** À 41,6 V à vide sur deux packs, la demande simultanée de 120, 120, 80 et 80 N·m, aux vitesses 1, 1, 0 et 0 rad/s, demande 2 580,06 W. Il manque 96,35 W au plafond de [POWER.md](POWER.md). Les 69,61 A dépassent les 66,67 A alloués au contacteur et les 24,46 A de chaque roue dépassent les 20 A du départ. Le calcul conserve ces échecs. Aucun fichier de commande ou de simulation n’est modifié.

Cette étude sert à **écarter des commandes avant une nouvelle simulation**. Elle donne aussi les raisons d’un refus et des bornes de travail à vitesse donnée. Une demande qui passe les limites de pointe peut encore dépasser le domaine soutenu. La durée admissible de ce dépassement est inconnue. La conformité du matériel reste à établir.

## Trois lectures d’une même demande

- **Référence publiée.** `audit_power.screen` utilise la dissipation cuivre et le plus grand travail mécanique positif par unité de temps à l’une des deux extrémités de chaque pas, axe par axe. La source résout le point haut de décharge sans chute supplémentaire dans les départs. Le contrôle couple-vitesse suit le début du pas en traction. La loi de [BRANCH.md](BRANCH.md) donne séparément un facteur commun de réduction à tension fixe.
- **Équilibre électrique.** `assess(...).root_ok` impose à la fois les limites de couple, de courant de phase, de courant continu, de tension et de vitesse, avec les chutes du réseau décrit ci-dessous. Le calcul traite les deux sens de puissance en valeur absolue. Il ne crédite aucune régénération.
- **Domaine de commande proposé.** `assess(...).admitted` ajoute la garde conservatrice de [BRANCH.md](BRANCH.md), étendue aux majorations retenues et au retour commun. `audit_envelope.py` vérifie sur chaque ligne que ce domaine n’accepte aucun pas nécessitant une réduction d’après la loi publiée. Les rapports conservent les demandes entières, y compris les refus. Les facteurs calculés n’ont jamais été appliqués aux traces.

L’ordre des axes est **roue gauche, roue droite, bras avant, bras arrière**. Les vitesses et les couples sont ceux de sortie de chaque actionneur. La vitesse relative de l’axe ne se déduit pas de la seule vitesse du châssis.

## Ce que voit le pilote

`control/wbc.motor_limit` prépare une table de couple de roue à la tension par défaut de 48 V en fonction de la vitesse au sol. Dans `sim/model.Robot.apply`, la limite de `spec.torque_limit` est appliquée si le produit couple × vitesse est positif. Dans les autres cas, seule la limite de couple de pointe s’applique à cet endroit. L’énergie de `Robot.step` utilise la vitesse après intégration.

Dans `bench/getup/take.py`, le modèle C7 à 48 V applique aussi sa propre loi de batterie en parallèle. Le calcul ultérieur de `cad/replay_getup_power.py` réintègre les commandes à la tension minimale de la prise, puis vérifie la dernière vitesse et l’identité des couples. Notre relecture vérifie les tableaux enregistrés et les données de ce recalcul. Elle n’exécute pas de nouvelle intégration mécanique.

Le pilote peut soumettre une demande à `assess` ou à `advice` en amont d’une étude. Pour la vitesse, `horizon` applique

$$
w_i=|\widehat\omega_i|+e_i+a_i(\ell+h).
$$

L’erreur de mesure $e_i$, l’accélération absolue maximale $a_i$, le délai complet $\ell$ et la durée de maintien $h$ doivent couvrir toute la période jusqu’au prochain renouvellement effectif. Inclure l’âge de la mesure. La borne d’accélération doit rester valable pour toutes les commandes candidates, contacts compris. Une impulsion de contact imprévisible invalide cette hypothèse. Les traces ne fournissent que les deux extrémités des pas de 2 ms. Le maximum de leurs valeurs absolues est un **indicateur échantillonné**. Il ne borne pas un pic dans le pas et ne constitue pas un prédicteur disponible au pilote.

## Calcul de l’enveloppe

### Charges et phases

On choisit une valeur majorante du couple réel $x_i=(1+g)|T_i|+b$ et de la vitesse absolue $W_i=w_i+d$. On prend $k_t$ minoré, les paramètres $R_\ell,L_\ell,k_e$ majorés. L’estimation de phase efficace est $x_i/k_t$, sa crête équivalente $j_i=\sqrt 2 x_i/k_t$. Avec $\Omega_i=9W_i$, vitesse du rotor en rad/s, et 21 paires de pôles,

$$
E_i=\sqrt{2/3}\ k_e\,\Omega_i\,30/(1000\pi),\quad
M_i=\sqrt 3\,\mathrm{hypot}\left(E_i+R_\ell j_i/2,\ 21\,\Omega_i L_\ell j_i/2\right).
$$

$M_i$ est la tension continue nécessaire dans le cercle de tension de `spec.torque_limit`, avec le signe le plus exigeant. Une force contre-électromotrice déjà excessive à couple nul fait refuser même une commande nulle. L’outil ne suggère alors aucune réduction scalaire.

$$
P_i=1{,}5\,R_\ell(x_i/k_t)^2+x_i W_i+3+\Delta P_\mathrm{var},\qquad
A=\mathrm{auxiliary}()[0]-4\times 3+\Delta P_\mathrm{bus}.
$$

Les 3 W de veille de chaque variateur sont inclus une seule fois. À majorations nulles, les auxiliaires et veilles totalisent 76,11 W. Les phases alternatives, le courant continu d’entrée et le courant total du bus restent des grandeurs distinctes.

### Portée du modèle moteur

Les valeurs de base viennent de `spec.RS04` pour le RobStride 04. Le calcul conserve le rapport de réduction de 9, le couple par ampère efficace de 2,1 N·m/A, la résistance et l’inductance de ligne de 0,16 Ω et 0,211 mH et la constante de force contre-électromotrice de 16,9 V efficaces entre lignes par millier de tours par minute du rotor. Il utilise un régime sinusoïdal établi, des phases symétriques et un courant de couple sans défluxage. Le couple à la sortie et les pertes résistives servent à estimer une puissance. Les courants ne sont pas des échantillons de la commutation du pont.

Il manque notamment les courbes couple-vitesse avec courant de phase mesuré, le rendement du réducteur dans les deux sens, les pertes fer et variateur, la saturation, les variations thermiques de la résistance et des aimants, et la réserve de modulation. Le terme inductif modélise la réactance synchrone. Les variations rapides de courant, l’ondulation, la dynamique de la boucle, les temps de coupure et la charge du condensateur de bus sont absents. Une boîte de pertes constante n’est défendable que si elle couvre les pertes réelles sur tout le domaine étudié.

### Limites simultanées

| Limite de calcul | Pointe | Domaine soutenu de simulation |
|---|---:|---:|
| Couple par axe, deux packs / un pack | 120 / 80 N·m | 40 / 40 N·m |
| Crête de phase équivalente | 90 A | 27 A |
| Entrée DC de chaque roue | 20 A | 12 A |
| Entrée DC de chaque bras | 20 A | 8 A |
| Retour sous chaque moyeu | 40 A | 20 A |
| Alimentation des convertisseurs | 5 A | 3,5 A |
| Courant total retenu, deux packs équilibrés | 66,67 A | 27,33 A |
| Courant total retenu, un pack | 40 A | 20 A |

Le maximum XT30 de 20 A s’applique même pour un pas de 2 ms. Aucune courbe de surcharge des contacts n’est disponible. Vérifier la référence effective et la terminaison 14 AWG. Pour le régime soutenu, le calcul applique prudemment les 27 A nominaux de `spec.RS04` à la crête équivalente, en plus des 40 N·m nominaux. À 40 N·m le modèle donne 26,94 A de crête. La convention exacte de la fiche du variateur et le refroidissement restent à confirmer.

Le partage par pack est borné par $\beta$ du courant total, avec $\beta=1$ à un pack, $\beta=0{,}5$ pour deux packs identiques. Les limites par pack sont le minimum du BMS à 60/1,5 A à deux packs ou 60/1,2 A à un seul, des trois cellules parallèles à 25/1,5 A chacune et du SBS50 à 50 A. Le calcul conserve les limites communes de 80/1,2 A et 110/1,2 A de `supply.ratings`. Il attribue au contacteur toute la consommation, auxiliaires compris. En régime soutenu il impose aussi le budget WAGO de 41/1,5 A à chaque pas. Sa tenue aux impulsions reste inconnue.

**Contrainte supplémentaire sur le retour.** Dans `wiring.py`, les négatifs des deux côtés se rejoignent à l’avant. L’hypothèse est une décharge positive sans courant de circulation, avec auxiliaires sur le bus arrière droit. Notons $D_L,D_R$ les sommes des départs de chaque côté (roue gauche et bras arrière à gauche), $J_L,J_R$ les courants de pack et $a$ celui des auxiliaires. Les retours sous les moyeux portent $J_L$ et $J_R-a$. Le pont avant porte $D_R$ sur le positif et $D_L-J_L$ au signe près sur le négatif. Le pont positif arrière porte $J_R-a$. La valeur absolue d’une différence de deux courants positifs est bornée par leur maximum. Chaque somme locale est déjà limitée à 40 ou 20 A. En bornant aussi $\beta I$ par 40 ou 20 A, les quatre liaisons restent dans leurs allocations. Cette contrainte prudente sur les courants n’établit pas le partage réel des packs.

Ainsi, le cas à un pack et quatre axes à 80 N·m passe historiquement avec 1 629,31 W et 45,71 A sous le plafond de `supply.py` à 50 A. La nouvelle politique de simulation le refuse en raison du retour commun. Les 40 A sont une allocation de projet du faisceau. L’outil n’attribue aucune nouvelle valeur nominale au BMS.

### Réseau et preuve du test direct

Le modèle est une source de Thévenin $U,r$, un nœud commun $V$, les auxiliaires de puissance $A$ et quatre départs de résistance aller-retour $r_i$. À la base, $U=41{,}6$ V et $r=(13\times0{,}022/3+0{,}035)/n$ Ω pour $n$ packs. Les majorations augmentent $r$ et réduisent $U$. Dans ce modèle concentré, un supplément de résistance partagé s’applique à la totalité du courant. Il ne reconstitue pas le schéma distribué des retours.

Pour $V$ donné, le courant sur la branche haute de tension de chaque départ s’écrit

$$
I_i(V)=\frac{2P_i}{V+\sqrt{V^2-4r_iP_i}},\qquad
C_i=V-r_i I_i,\qquad
S(V)=A/V+\sum_i I_i(V).
$$

Pour la tension minimale $V_0=34{,}5$ V, les plafonds de courant de départ $B_i$, du convertisseur $B_a$ et du bus $B$, définir

$$
c_i=\max(V_0,P_i/B_i,M_i),\quad
H=\max\left(U-r B,\ A/B_a,\ \max_i(c_i+r_iP_i/c_i)\right).
$$

Sur la branche haute, $C_i\ge c_i$ équivaut à $V\ge c_i+r_iP_i/c_i$ car $r_i B_i<V_0$. Le discriminant est positif dès cette tension. Le terme $U-rB$ applique la limite du courant total au point d’équilibre. Pour $V\ge H$, la dérivée $I_i'=-I_i/(C_i-r_i I_i)$ donne la condition suffisante vérifiée par `limits`

$$
r\left(A/V_0^2+\sum_i B_i/(V_0-r_i B_i)\right)<1.
$$

Alors $F(V)=V+rS(V)-U$ est strictement croissante sur ce domaine. Puisque $F(U)\ge0$ dès que $H\le U$, il existe un unique point admissible dans $[H,U]$ **si et seulement si** $H+rS(H)\le U$. Cette condition implique déjà $H\le U$. Ajouter les limites de couple et de phase donne `root_ok`. La quantité `voc_gap` est $-F(H)$, une marge pour ce test. Les tensions et courants estimés à la demande réelle sont calculés séparément par `point`, avec vérification du bilan de puissance. La convergence dynamique du variateur et du bus capacitif ne découle pas de cette unicité statique.

Réduire les puissances ou les résistances, ou relever la tension à vide, diminue $F$ à la tension de l’ancien point faisable. La nouvelle racine haute se situe au moins aussi haut. Les courants diminuent, les tensions terminales augmentent et les contraintes de courant conservent leur marge. Les fonctions de charge et de tension moteur augmentent avec les incertitudes retenues. On peut donc tester un seul coin de leur boîte, sous les hypothèses du modèle, et chercher par dichotomie la limite d’un rayon de commandes. Les hypothèses de partage et de pertes doivent elles-mêmes être garanties dans toute la boîte.

Le domaine proposé exige aussi $P_i\le V_0 B_i$, $A\le V_0B_a$ et $A+\sum_iP_i\le V_0B$. À deux packs équilibrés en pointe, cela conserve 690 W par départ avec électronique et 2 300 W au total. À un pack, le budget supplémentaire de retour ramène ce dernier seuil de 1 725 à 1 380 W. Les courants sont ainsi bornés à la tension plancher. Le contrôle d’équilibre reste nécessaire pour garantir qu’on atteint cette tension et la tension moteur malgré les résistances.


## Quatre jeux de paramètres

| Nom dans le rapport | Hypothèses |
|---|---|
| `base` | Paramètres publiés à faible charge, sans supplément de résistance |
| `hot` | Même cas, avec les deux conducteurs de chaque départ à 80 °C |
| `coil` | Identique à `hot`, plus le bobinage à 80 °C si la résistance de ligne de 0,16 Ω est celle du cuivre à 20 °C |
| `stress` | Variante de `hot` cumulant les écarts exploratoires ci-dessous |

La boucle 14 AWG utilise $2L \times 0{,}0083 (1+0{,}00393 \times 60)$ Ω pour $L=0{,}35$ m aux roues et 0,45 m aux bras. Le supplément de `coil` vaut 23,58 % de la résistance de ligne. La température de référence effective de cette résistance est inconnue.

Le scénario `stress` retient 41,2 V à vide, une résistance de pack accrue de 10 %, un partage jusqu’à 55/45, 25 mΩ communs supplémentaires, 2 mΩ de contacts par boucle, 5 W supplémentaires par variateur et 10 W sur le bus. Le couple réel est majoré de 1 % et 0,1 N·m, la vitesse de 0,1 rad/s. Le calcul réduit $k_t$ de 3 % et majore $R_\ell$ de 10 %, $L_\ell$ de 5 % et $k_e$ de 3 %. Ces valeurs ont été **choisies pour explorer la sensibilité**. Aucune mesure ne démontre qu’elles bornent le matériel. `coil` et `stress` sont deux hypothèses distinctes de température et de dispersion. Une protection matérielle exigerait les pertes maximales réelles, les résistances de chemin et les conditions thermiques mesurées.

## Résultats à 500 Hz

Les 21 enregistrements réunissent **131 245 pas**. Les trois archives et le fichier de roulage sont identifiés par SHA-256 avant lecture. Les deux prises d’escalier ont une file de trois commandes de 2 ms initialisée à zéro. L’audit vérifie que la commande effectivement présentée à `Robot.apply` égale le couple livré. Les trois dernières commandes émises en attente d’application n’appartiennent pas aux pas exécutés. Pour le roulage et les escaliers, `audit_power.trace` vérifie aussi la continuité et l’énergie intégrée.

Pour chaque redressement, l’audit compare la demande, le couple appliqué, le calcul parallèle C7 et `forces500.npz`. Il vérifie l’horloge, les vitesses, la tension et les courants de départ archivés. Le dernier pas utilise sa véritable vitesse finale. Aucune valeur n’est interpolée ou écrêtée. Les 14 essais p60 à 35,5804 kg, le témoin et les trois essais à 35,6860 kg couvrent le mouvement de 8 s. Le relevé préalable est hors de ce périmètre.

| Trace | Pas | Puissance publiée max. | Départ publié max. | Crête de phase max. | Refus de pointe `base` | Pas hors soutenu `base` | Plus long groupe hors soutenu |
|---|---:|---:|---:|---:|---:|---:|---:|
| Roulage | 26 000 | 115,85 W | 0,59 A | 3,41 A | 0 | 0 | 0 ms |
| Escalier du film | 16 607 | 1 118,47 W | 14,92 A | 56,20 A | 0 | 1 649 | 772 ms |
| Escalier à 35,6860 kg | 16 638 | 1 082,93 W | 14,21 A | 54,21 A | 0 | 1 620 | 772 ms |
| Redressement témoin à 100° | 4 000 | 2 079,91 W | 27,43 A | 67,34 A | 12 | 26 | 16 ms |
| p60 du film à 100° | 4 000 | 1 110,19 W | 15,92 A | 40,41 A | 0 | 51 | 26 ms |
| p60 à 100° et 35,6860 kg | 4 000 | 1 074,01 W | 15,40 A | 40,41 A | 0 | 51 | 26 ms |

Toutes les lignes de ce tableau utilisent deux packs. Les maxima de colonnes ne sont pas forcément simultanés. La puissance et le courant de départ des colonnes « publié » concernent le modèle positif. Les refus utilisent la valeur absolue de la puissance mécanique. Par exemple l’escalier du film atteint alors 14,98 A sur un départ, contre 14,92 A dans le modèle publié.

**Durées.** Pour l’escalier du film, les 1 649 pas hors domaine soutenu totalisent 3,298 s réparties en 52 groupes. La roue gauche dépasse la crête équivalente de 27 A pendant 604 ms consécutives. Pour p60 du film, 51 pas représentent 102 ms en sept groupes. Les intégrales $I^2t$, les valeurs efficaces de trace et les maxima efficaces sur fenêtres glissantes de 100 ms, 1 s et 8 s sont des indicateurs de sollicitation. La colonne `phase_equiv` intègre $j_i/\sqrt 2$. Il ne s’agit pas de mesures de formes d’onde. Ni ces fenêtres ni le calibre d’un fusible ne justifient une durée de surcharge.

| Scénario, tous les pas | Refus d’équilibre à deux packs | Refus de pointe à deux packs | Hors soutenu à deux packs | Refus de pointe à un pack |
|---|---:|---:|---:|---:|
| `base` | 8 | 12 | 4 224 | 24 |
| `hot` | 8 | 12 | 4 224 | 24 |
| `coil` | 13 | 20 | 4 249 | 34 |
| `stress` | 14 | 25 | 4 350 | 76 |

- À deux packs en `base` et `hot`, seul le témoin historique échoue en pointe. Sur 12 pas refusés, 8 échouent déjà à l’équilibre. Avec un pack en `base`, la limite de 80 N·m refuse aussi cinq pas d’escalier du film et trois pas de l’autre montée.
- À deux packs en `stress`, hors témoin, les 20 autres enregistrements conservent une racine admissible. Le plus fort courant de départ est de 18,69 A et la plus faible tension de variateur de 37,13 V. La garde de 690 W refuse pourtant huit des quatorze variantes p60 à la masse du film, un pas chacune, et deux pas à 101° à la nouvelle masse. En `coil`, quatre des quatorze variantes et une des trois prises à la nouvelle masse subissent un refus.
- **Cas limite du film.** Au pas 1 108, de 2,216 à 2,218 s du redressement à 100°, la roue droite demande 59,654 N·m. La vitesse absolue atteint 7,388 rad/s aux extrémités. `stress` majore la puissance du départ à 691,620 W. La racine donne 38,293 V et 18,061 A. Le refus vient de la garde de 690 W. La limite conditionnelle est ici de 59,548 N·m. Ce calcul ne permet pas de substituer cette commande à celle de la trace.
- À couples figés, `extra_speed_rad_s` recherche par dichotomie la même majoration admissible sur les quatre axes à tous les pas. À deux packs en `base`, l’escalier du film garde 1,103 rad/s et p60 du film 0,882 rad/s. Dans `stress`, il ne reste que 0,025 rad/s à l’escalier du film et p60 du film est déjà refusé. Cette marge quantifie la précision requise dans le modèle. Elle ne prouve aucune borne de prédiction.

## Utilisation avant simulation

Exemple de demande indépendante des traces, avec valeurs d’erreur et d’accélération illustratives.

```python
from envelope import STRESS, advice, horizon

w = horizon([4, -4, 0, 0], [0.2]*4, [100]*4, latency_s=0.006, hold_s=0.002)
print(advice([55, -55, 10, 10], w, packs=2, box=STRESS))
```

`REFUSE` écarte une demande de pointe. `PEAK_ONLY_DURATION_UNKNOWN` signale qu’au moins un seuil soutenu est franchi. `SUSTAINED_BOX` indique que les deux jeux d’inégalités sont satisfaits. Pour explorer une manœuvre sans hypothèse de durée, conserver uniquement ce dernier statut. Ce choix ne vaut pas autorisation sur banc.

`common_scale` est la plus grande fraction de la demande commune admise dans chaque domaine, à vitesse et incertitudes fixées. Les 45 itérations gardent la borne inférieure faisable. La valeur `None` signifie qu’aucune fraction, même nulle, n’est admissible. `conditional_Nm` donne pour chaque axe son plafond en conservant les trois autres inchangés. **Ne pas composer ces quatre plafonds.** Par exemple, quatre demandes de 106 N·m à vitesse nulle respectent séparément les 20 A par départ et dépassent pourtant le plafond du bus. À l’inverse, un seul axe à 120 N·m et 1 rad/s surcharge son départ malgré la réserve globale.

Un changement de commande impose une nouvelle simulation avec capteurs, délais, contacts, efforts, freinage et stabilité. La présente loi ne valide ni la charge régénérative, ni l’écrêteur, ni la perte soudaine d’un pack, ni les courants de circulation entre packs inégalement chargés. Elle suppose une répartition équilibrée dans chaque groupe de trois cellules et une borne indépendante sur le partage entre packs. Les échauffements localisés, répétitions, protections, appels transitoires et commutations restent à mesurer.

## Reproduction

Placer les trois scripts ensemble, par exemple dans `mk3/cad`. Python ≥ 3.11 et NumPy suffisent pour cette étude. Le contrôle historique complet de `calc_body` dans `test_supply` requiert aussi l’environnement CAO. Les archives attendues sont `GYRA-Redressement-60.zip`, `GYRA-Inerties-35686.zip` et `GYRA-Escalier-35686.zip`. Le roulage est lu dans `mk3/autonomy/tools/rolling/proof/raw.npz`. Exécuter depuis le répertoire des trois scripts, avec des chemins absolus adaptés.

```sh
M=/chemin/vers/mk3
export PYTHONPATH="$M/cad:$M"
python -m unittest -v test_envelope test_branch_power test_supply
python audit_envelope.py /chemin/vers/archives --out resultat.json
```

Le rapport doit être créé à un chemin neuf. **La commande d’audit termine volontairement avec le code 1** après écriture d’un rapport complet puisque le cas de dimensionnement est refusé. Une erreur de provenance ou un contrôle incohérent interrompt le calcul. Vérifier le message final et la présence du rapport avant d’interpréter un code de retour.

Les 14 tests propres à cette étude incluent 8 000 cas de comparaison avec une résolution indépendante par itération des quatre tensions, 1 400 comparaisons à la décharge analytique de `supply`, et la comparaison de la tension moteur à la courbe inverse de `spec`. Ces tests numériques ne remplacent pas les données du fournisseur.

Le rapport contient les empreintes des fichiers, le détail des hypothèses et les résultats pour chaque prise. Dans `records`, la clé `"2"` ou `"1"` indique le nombre de packs. `published` reproduit `audit_power`. Pour les quatre hypothèses, `root_refused` regroupe les violations du point de fonctionnement, du couple ou des phases, `peak_refused` y ajoute la garde fixe. `outside_sustained` utilise les valeurs soutenues. Les motifs de refus peuvent se recouvrir. `rejected_intervals_index` contient les intervalles d’indices de pointe, à partir de zéro, borne de fin exclue. `worst_scale_witness` conserve la demande qui nécessiterait le plus grand changement relatif. Les nombres de l’étude ne qualifient ni une mission complète ni un autre jeu d’inerties.

## Étude complémentaire

[Répartition du couple à deux packs](DISPATCH.md) décrit le calcul des commandes avant retard, les essais en boucle fermée, les limites de recharge et les budgets impulsionnels à qualifier.
