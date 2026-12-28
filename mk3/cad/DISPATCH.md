# Répartir le couple à deux packs

**Étude numérique.** Le [répartiteur](torque_dispatch.py) peut être appelé en amont d'une file de commandes de simulation. Il ne modifie aucun pilote par défaut. Les essais suivants portent sur le modèle de 35,686 kg, un escalier rectiligne et trois lâchers. Le contacteur et les départs restent trop justes pour la demande simultanée sans limitation de [POWER](POWER.md). L'étude de commande ne change aucune valeur de composant.

## Ce qui a été rejoué

Le simulateur a réintégré les contacts après modification des couples, avant les 6 ms de retard sur l'escalier. Le redressement utilise les observations de vitesse retardées et applique ses consignes aux deux modèles d'actionneur. Les bornes électriques sont calculées en parallèle. Les creux de tension ne modifient pas dynamiquement la batterie du simulateur. Les 52 023 commandes enregistrées lors des huit essais de 2 ms ont été reproduites à l'identique avec ce module, y compris les quatre contre-épreuves.

| Cas | Domaine retenu | Pas modifiés / total | Résultat simulé | Départ max. | Bus max. | Phase max. | Tension min. aux axes |
|---|---|---:|---|---:|---:|---:|---:|
| Sept marches, graine 33001 | Pointe | 483 / 16 639 | 33,278 s | 17,73 A | 42,42 A | 50,70 A | 36,96 V |
| Lâcher 99° | Continu | 81 / 4 000 | Conduite à 6,59 s | 9,25 A | 18,49 A | 27,00 A | 39,33 V |
| Lâcher 100° | Continu | 96 / 4 000 | Conduite à 6,73 s | 9,21 A | 17,24 A | 27,00 A | 39,45 V |
| Lâcher 101° | Continu | 104 / 4 000 | Conduite à 6,70 s | 9,25 A | 17,54 A | 27,00 A | 39,42 V |

Les maxima sont distincts et calculés aux extrémités des pas, à 41,2 V à vide. Ils majorent la consommation sans crédit au freinage. Sur la montée, la demande majorée **avant** exécution atteint 19,31 A sur un départ et 54,51 A au bus dans le calcul de tension chargée. La valeur de calcul à tension fixe pour le service thermique atteint même 20,00 A et 56,53 A. La référence sans limiteur finissait en 33,276 s.

**Contre-épreuves.** Au régime continu, la montée s'interrompt à 22,768 s devant la première marche, avec trois alertes d'effort. En pointe, les trois redressements reviennent à la conduite à 6,67 s. Ils dépassent inutilement les seuils continus pendant respectivement 51, 51 et 61 pas. La portée du résultat se limite aux conditions simulées. Les images du film proviennent des prises déjà enregistrées.

## Hypothèses à contrôler avant chaque pas

Les axes suivent l'ordre de `envelope.AXES`, roue gauche, roue droite, bras avant, bras arrière. Toutes les valeurs de vitesse et couple sont rapportées à la sortie du réducteur. La boîte d'étude cumule [STRESS](ENVELOPE.md) et la hausse de résistance du cuivre entre 20 et 80 °C. Elle suppose une dégradation de 3 % du couple par ampère, une résistance de ligne multipliée par 1,10 × 1,2358, deux packs actifs et un partage 45/55 au pire sans courant de circulation, dans les deux sens.

Le pilote lit la vitesse signée y et demande un couple de signe s. Les enveloppes portent sur tout le retard et le maintien de la commande.

    W = min(17,5, |y| + h)
    −s ω ≤ −s y + j
    b = max(0, min(W, −s y + j) + 0,1)

| Cas | h en rad/s | j en rad/s |
|---|---|---|
| Marches | 1,5 / 1,5 / 2,5 / 4,5 | 2,5 / 2,5 / 2,5 / 4,5 |
| Lâchers | 3 / 3 / 2 / 2 | 3 / 3 / 3 / 3 |

Le plafond physique **indépendant** de 17,5 rad/s et les incréments dépendent de ces manœuvres. Les valeurs sont établies empiriquement puis contrôlées à chaque extrémité des pas simulés. Le maximum mesuré en simulation atteint 17,4831 rad/s. Entre les points, la garantie manque. Toute mesure excessive, non finie ou incomplète entraîne un refus. Utiliser une nouvelle étude des délais, accélérations et erreurs de mesure avant de transposer la loi à un autre terrain ou à une fréquence différente.

## Trois opérations décroissantes sur les modules

1. **Décharge.** Soient t le module commandé, x = 1,01 t + 0,1, w = W + 0,1 et k = √2 / (0,97 Kt). La puissance majorante par axe vaut P = a x² + w x + 8, avec a = 0,75 Rligne k². On projette la demande au sens euclidien sur les bornes individuelles et le budget commun. Le plafond de chaque axe est le plus petit de ceux donnés par la phase, le couple et la racine positive de P ≤ 34,5 Aᵢ. Ici Aᵢ désigne le courant alloué à cet axe. Pour un multiplicateur λ positif du budget global, l'optimum avant saturation de chaque coordonnée vaut

       tᵢ = (|uᵢ| − λ × 1,01 × (2a × 0,1 + wᵢ)) / (1 + 2λa × 1,01²).

   On borne chaque résultat entre zéro et son plafond. La puissance décroît avec λ. Une dichotomie donne le premier multiplicateur admissible pour ΣP + Paux ≤ 34,5 B. B vaut 66,67 A en pointe et 27,33 A en continu. L'arrondi dans le texte ne remplace pas les divisions exactes du programme.

2. **Recharge.** La puissance de retour est majorée par Σ[tᵢ bᵢ + (0,01 tᵢ + 0,1) wᵢ]. Le second terme couvre l'incertitude de couple, y compris une inversion près du zéro. La projection sur le demi-espace de retour et l'orthant positif soustrait un multiple de la pente propre à chaque axe. Les auxiliaires et les moteurs en traction n'apportent aucun crédit. Cette seconde projection ne peut qu'abaisser la demande de décharge.
3. **Tension.** Si un axe exige plus de 34,5 V pour sa vitesse, on vérifie la racine haute du circuit puis on contracte radialement si nécessaire. Pour chaque branche de résistance r et de puissance P, la borne de tension de bus à vérifier est v + rP/v où v est la plus grande de 34,5 V et de la tension moteur exigée. On prend le maximum sur les axes et sur V₀ − R B, et on le note U. Les appels à `envelope.limits` vérifient la monotonie. On accepte si

       U + R (Paux / U + Σ 2P / (U + √(U² − 4rP))) ≤ V₀.

   Quand la modulation ne lie aucun axe, le test de budget suffit. Le module vérifie au chargement que V₀ − R B ≥ 34,5 + max(rᵢ Aᵢ) et que le convertisseur accepte les auxiliaires. Les tests comparent les résultats à la résolution indépendante de `envelope.assess`. Aucun optimum commun à toutes les contraintes n'est revendiqué.

## Retour d'énergie et service impulsionnel

L'étude suppose que **chaque** pack peut recevoir 10 A. La présence d'un chargeur externe 53,3 V et 10 A dans la nomenclature n'établit pas cette capacité sur le chemin de décharge. À 41,2 V, on borne la puissance restituée à 41,2 × 10 / 0,55 = 749,09 W. En imputant tout le courant de retour à la résistance majorée d'un seul pack et du chemin commun, la tension à vide doit rester au plus à 53,3 − 0,168367 × (10 / 0,55) ≈ 50,23879 V. Un appel à `admit` ou `Gate.step` exige la fenêtre non arrondie, deux packs et une autorisation explicite. Le calcul refuse une batterie pleine. Une ouverture BMS en cours de freinage demande une analyse transitoire et un arrêt sûr séparés. Aucun crédit n'est attribué au hacheur.

La garde de service suit sur treize voies l'excès d'intégrale de courant par rapport à la limite continue c.

    D₀ = 0
    Dₖ₊₁ = max(0, Dₖ + 0,002 (Iₖ² − c²))

Par récurrence, Dₖ est le plus grand excès sur les intervalles finissant en k. Conserver une même instance de `Gate` entre les manœuvres. Sans budget fourni pour l'ensemble des voies, le régime continu s'applique par défaut ou l'initialisation échoue si le tableau est incomplet. Les réserves épuisées peuvent réduire tous les couples simultanément. Un D nul ne prouve aucun retour à température ambiante.

Sur l'escalier retenu, 1 672 pas sortent du régime soutenu, soit 3,344 s au total. Le profil de consigne demande au moins 388,62 A²s au bus, 105,12 A²s sur le départ du bras arrière et 365,88 A²s sur la phase de la roue droite. Ces minima sont calculés après exécution. Les utiliser comme limites de qualification serait circulaire. Les diviser par deux change 853 demandes de montée en relecture à mesures figées. Il faut qualifier les courbes impulsionnelles, le refroidissement, les sertissages, l'acceptation de recharge, les seuils de chaque cellule et le fonctionnement dégradé avant un essai libre.

## Vérification

Depuis la racine du dépôt, avec NumPy installé, exécuter

```sh
cd mk3/cad
PYTHONPATH=.. python -m unittest -v test_torque_dispatch test_envelope test_branch_power test_supply
```

Le test intégré couvre 4 096 combinaisons signées, les cas de basculement des contraintes, la stationnarité de la première projection et le calcul temporel. Les traces fermées sont archivées séparément dans `GYRA-Courants-52.zip`, SHA-256 `ffa110674a08598b33d9c73a503745857d3c0bca64d97f57a5edbd2584ddbf29`. Dans le dossier extrait, lancer `python verify.py`, puis `PYTHONPATH=/chemin/mk3:/chemin/mk3/cad python check_commands.py . /chemin/mk3/cad/torque_dispatch.py`. Ces données permettent de vérifier les consignes et les calculs des trajectoires archivées.
