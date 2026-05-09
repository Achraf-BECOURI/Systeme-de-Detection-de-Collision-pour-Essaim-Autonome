/*
 * ============================================================================
 *  PROJET INDUSTRIEL — Système de Détection de Collision pour Essaim Autonome
 *
 *  Module   : collision_essaim.c
 *  Objectif : Identifier en temps réel la paire de drones la plus proche
 *             parmi un essaim de N = 10 000 micro-drones autonomes,
 *             afin de déclencher une manœuvre d'évitement préventive.
 *
 *  Algorithme : Divide & Conquer — Paire la plus proche en 3D
 *               Complexité temporelle : O(n log²n)
 *               (vs. O(n²) pour l'approche naïve — ~50 millions d'opérations)
 *
 *  Contraintes respectées :
 *    - Allocation dynamique unique via malloc (tas continu)
 *    - Zéro indexation par crochets [] — arithmétique pure de pointeurs
 *    - Code industriel commenté et sécurisé
 *
 *  Auteur  : Achraf BECOURI
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <float.h>
#include <time.h>

/* ============================== CONSTANTES ============================== */

#define N_DRONES      10000    /* Taille de l'essaim                       */
#define ESPACE_MAX    1000.0f  /* Espace aérien : cube de 1000m de côté    */

/* ===================== TOPOLOGIE DE LA DONNÉE ====================== */

/*
 * Structure hétérogène représentant un micro-drone dans l'espace 3D.
 * Champs :
 *   id — identifiant unique du drone (0 à N-1)
 *   x  — coordonnée sur l'axe longitudinal  (mètres)
 *   y  — coordonnée sur l'axe latéral        (mètres)
 *   z  — coordonnée sur l'axe vertical       (altitude, mètres)
 */
struct Drone {
    int   id;
    float x;
    float y;
    float z;
};

/*
 * Structure encapsulant le résultat de la recherche :
 * les identifiants des deux drones les plus proches et leur distance.
 */
struct ResultatCollision {
    int   id_drone_a;
    int   id_drone_b;
    float distance;
};

/* ================= FONCTIONS UTILITAIRES — POINTEURS ==================== */

/*
 * distance_euclidienne — Calcule la distance euclidienne 3D entre deux drones.
 *
 * Paramètres :
 *   a — pointeur vers le premier drone
 *   b — pointeur vers le second drone
 *
 * Retour : distance en mètres (float)
 *
 * Formule : sqrt((x_a - x_b)² + (y_a - y_b)² + (z_a - z_b)²)
 */
static float distance_euclidienne(const struct Drone *a, const struct Drone *b)
{
    float dx = a->x - b->x;
    float dy = a->y - b->y;
    float dz = a->z - b->z;
    return sqrtf(dx * dx + dy * dy + dz * dz);
}

/* ============== TRI FUSION — POINTEURS PURS ================ */

/*
 * Le tri fusion est utilisé pour ordonner les drones selon une coordonnée.
 * Complexité : O(n log n) — stable et prédictible pour le temps réel.
 *
 * IMPORTANT : Aucune utilisation de crochets []. Toute la navigation
 *             s'effectue via l'arithmétique des pointeurs.
 */

/*
 * fusionner_par_x — Fusionne deux sous-tableaux triés par coordonnée X.
 *
 * Paramètres :
 *   debut  — pointeur vers le début du premier sous-tableau
 *   milieu — pointeur vers le dernier élément du premier sous-tableau
 *   fin    — pointeur vers le dernier élément du second sous-tableau
 *   tampon — zone mémoire temporaire pour la fusion
 */
static void fusionner_par_x(struct Drone *debut, struct Drone *milieu,
                            struct Drone *fin, struct Drone *tampon)
{
    /* Nombre total d'éléments à fusionner */
    long n_total = (fin - debut) + 1;

    /* Pointeurs de parcours des deux sous-tableaux */
    struct Drone *gauche = debut;
    struct Drone *fin_gauche = milieu;
    struct Drone *droite = milieu + 1;
    struct Drone *fin_droite = fin;

    /* Pointeur d'écriture dans le tampon */
    struct Drone *ecrit = tampon;

    /* Fusion ordonnée : comparer les têtes des deux moitiés */
    while (gauche <= fin_gauche && droite <= fin_droite) {
        if (gauche->x <= droite->x) {
            *ecrit = *gauche;
            gauche++;
        } else {
            *ecrit = *droite;
            droite++;
        }
        ecrit++;
    }

    /* Copier les éléments restants de la moitié gauche */
    while (gauche <= fin_gauche) {
        *ecrit = *gauche;
        gauche++;
        ecrit++;
    }

    /* Copier les éléments restants de la moitié droite */
    while (droite <= fin_droite) {
        *ecrit = *droite;
        droite++;
        ecrit++;
    }

    /* Recopier le tampon fusionné dans la zone d'origine */
    {
        struct Drone *src = tampon;
        struct Drone *dst = debut;
        long i;
        for (i = 0; i < n_total; i++) {
            *(dst + i) = *(src + i);
        }
    }
}

/*
 * tri_fusion_x — Tri fusion récursif des drones par coordonnée X.
 *
 * Paramètres :
 *   debut  — pointeur vers le premier élément
 *   fin    — pointeur vers le dernier élément
 *   tampon — zone tampon pré-allouée (même taille que le tableau)
 */
static void tri_fusion_x(struct Drone *debut, struct Drone *fin,
                          struct Drone *tampon)
{
    if (debut >= fin) return;   /* Cas de base : 0 ou 1 élément */

    /* Calcul du point de partage via arithmétique de pointeurs */
    struct Drone *milieu = debut + ((fin - debut) / 2);

    /* Appels récursifs sur les deux moitiés */
    tri_fusion_x(debut, milieu, tampon);
    tri_fusion_x(milieu + 1, fin, tampon);

    /* Fusion des deux moitiés triées */
    fusionner_par_x(debut, milieu, fin, tampon);
}

/*
 * fusionner_par_y — Fusionne deux sous-tableaux triés par coordonnée Y.
 *                   Identique à fusionner_par_x mais compare sur Y.
 */
static void fusionner_par_y(struct Drone *debut, struct Drone *milieu,
                            struct Drone *fin, struct Drone *tampon)
{
    long n_total = (fin - debut) + 1;

    struct Drone *gauche = debut;
    struct Drone *fin_gauche = milieu;
    struct Drone *droite = milieu + 1;
    struct Drone *fin_droite = fin;
    struct Drone *ecrit = tampon;

    while (gauche <= fin_gauche && droite <= fin_droite) {
        if (gauche->y <= droite->y) {
            *ecrit = *gauche;
            gauche++;
        } else {
            *ecrit = *droite;
            droite++;
        }
        ecrit++;
    }

    while (gauche <= fin_gauche) {
        *ecrit = *gauche;
        gauche++;
        ecrit++;
    }

    while (droite <= fin_droite) {
        *ecrit = *droite;
        droite++;
        ecrit++;
    }

    {
        struct Drone *src = tampon;
        struct Drone *dst = debut;
        long i;
        for (i = 0; i < n_total; i++) {
            *(dst + i) = *(src + i);
        }
    }
}

/*
 * tri_fusion_y — Tri fusion récursif des drones par coordonnée Y.
 */
static void tri_fusion_y(struct Drone *debut, struct Drone *fin,
                          struct Drone *tampon)
{
    if (debut >= fin) return;

    struct Drone *milieu = debut + ((fin - debut) / 2);

    tri_fusion_y(debut, milieu, tampon);
    tri_fusion_y(milieu + 1, fin, tampon);

    fusionner_par_y(debut, milieu, fin, tampon);
}

/* =========== ALGORITHME DIVIDE & CONQUER — PAIRE PLUS PROCHE ============ */

/*
 * PRINCIPE DE L'ALGORITHME (adaptation 3D) :
 *
 * 1. Trier l'essaim par coordonnée X                       — O(n log n)
 * 2. Diviser l'essaim en deux moitiés (gauche / droite)
 * 3. Résoudre récursivement dans chaque moitié
 * 4. Soit δ = min(δ_gauche, δ_droite)
 * 5. Construire la « bande » : drones dont |x - x_médian| < δ
 * 6. Trier la bande par Y, puis pour chaque drone, comparer
 *    avec ses voisins proches en Y (nombre borné par argument
 *    de compacité géométrique en 3D ≈ 30 voisins max)
 * 7. Retourner le minimum global
 *
 * Complexité totale : O(n log²n)
 */

/* Nombre maximum de voisins à vérifier dans la bande (borne 3D) */
#define VOISINS_BANDE_MAX 30 /* borne empirique suffisante pour la compacité géométrique en 3D */

/*
 * paire_proche_force_brute — Recherche exhaustive pour les petits groupes.
 *
 * Utilisée comme cas de base de la récursion lorsque le sous-ensemble
 * contient peu de drones (≤ 3). Complexité O(n²) sur un n très petit.
 *
 * Paramètres :
 *   debut — pointeur vers le premier drone du sous-ensemble
 *   fin   — pointeur vers le dernier drone du sous-ensemble
 *
 * Retour : structure ResultatCollision contenant la paire minimale.
 */
static struct ResultatCollision paire_proche_force_brute(
    struct Drone *debut, struct Drone *fin)
{
    struct ResultatCollision resultat;
    resultat.distance = FLT_MAX;
    resultat.id_drone_a = -1;
    resultat.id_drone_b = -1;

    struct Drone *pi;  /* Pointeur itérateur externe */
    struct Drone *pj;  /* Pointeur itérateur interne */

    for (pi = debut; pi <= fin; pi++) {
        for (pj = pi + 1; pj <= fin; pj++) {
            float d = distance_euclidienne(pi, pj);
            if (d < resultat.distance) {
                resultat.distance    = d;
                resultat.id_drone_a  = pi->id;
                resultat.id_drone_b  = pj->id;
            }
        }
    }

    return resultat;
}

/*
 * paire_proche_recursif — Cœur de l'algorithme Divide & Conquer.
 *
 * Paramètres :
 *   essaim_x   — sous-tableau trié par X (modifiable pour la bande)
 *   debut      — pointeur vers le premier drone
 *   fin        — pointeur vers le dernier drone
 *   tampon     — zone mémoire temporaire pour les tris internes
 *   bande      — zone mémoire temporaire pour les drones de la bande
 *
 * Retour : ResultatCollision de la paire la plus proche dans [debut, fin].
 */
static struct ResultatCollision paire_proche_recursif(
    struct Drone *debut, struct Drone *fin,
    struct Drone *tampon, struct Drone *bande)
{
    /* Nombre de drones dans le sous-ensemble courant */
    long n = (fin - debut) + 1;

    /* ---- CAS DE BASE ---- */
    /* Pour 3 drones ou moins, la force brute est optimale */
    if (n <= 3) {
        return paire_proche_force_brute(debut, fin);
    }

    /* ---- ÉTAPE DE DIVISION ---- */
    /* Point médian : partage l'essaim en deux moitiés */
    struct Drone *milieu = debut + (n / 2);
    float x_median = milieu->x;  /* Coordonnée X de la frontière */

    /* ---- RÉSOLUTION RÉCURSIVE ---- */
    /* Résoudre indépendamment dans chaque moitié */
    struct ResultatCollision res_gauche = paire_proche_recursif(
        debut, milieu - 1, tampon, bande);

    struct ResultatCollision res_droite = paire_proche_recursif(
        milieu, fin, tampon, bande);

    /* ---- COMBINAISON : sélection du δ minimal ---- */
    struct ResultatCollision meilleur;
    if (res_gauche.distance <= res_droite.distance) {
        meilleur = res_gauche;
    } else {
        meilleur = res_droite;
    }
    float delta = meilleur.distance;

    /* ---- CONSTRUCTION DE LA BANDE ---- */
    /*
     * Collecter tous les drones dont la coordonnée X est à moins
     * de δ du plan de séparation x_median.
     * Ces drones pourraient former une paire inter-moitiés plus proche.
     */
    struct Drone *ptr_bande = bande;
    long n_bande = 0;
    struct Drone *parcours;

    for (parcours = debut; parcours <= fin; parcours++) {
        float ecart_x = parcours->x - x_median;
        /* Valeur absolue sans fonction — branchless */
        if (ecart_x < 0) ecart_x = -ecart_x;

        if (ecart_x < delta) {
            *(ptr_bande + n_bande) = *parcours;
            n_bande++;
        }
    }

    /* ---- TRI DE LA BANDE PAR Y ---- */
    /*
     * Trier la bande par coordonnée Y permet de limiter les comparaisons :
     * seuls les voisins proches en Y doivent être testés.
     */
    if (n_bande > 1) {
        tri_fusion_y(bande, bande + n_bande - 1, tampon);
    }

    /* ---- RECHERCHE DANS LA BANDE ---- */
    /*
     * Pour chaque drone de la bande, comparer avec les VOISINS_BANDE_MAX
     * drones suivants (triés par Y). En 3D, l'argument de compacité
     * géométrique garantit qu'on ne dépasse pas ~30 comparaisons utiles
     * par drone dans la bande.
     */
    {
        long i, j;
        for (i = 0; i < n_bande; i++) {
            struct Drone *drone_i = bande + i;

            /* Borne supérieure : min(i + VOISINS_BANDE_MAX, n_bande) */
            long j_max = i + VOISINS_BANDE_MAX;
            if (j_max > n_bande) j_max = n_bande;

            for (j = i + 1; j < j_max; j++) {
                struct Drone *drone_j = bande + j;

                /* Élagage : si l'écart en Y dépasse δ, les suivants aussi */
                float ecart_y = drone_j->y - drone_i->y;
                if (ecart_y >= delta) break;

                float d = distance_euclidienne(drone_i, drone_j);
                if (d < delta) {
                    delta = d;
                    meilleur.distance   = d;
                    meilleur.id_drone_a = drone_i->id;
                    meilleur.id_drone_b = drone_j->id;
                }
            }
        }
    }

    return meilleur;
}

/*
 * detecter_collision — Point d'entrée de l'algorithme de détection.
 *
 * Paramètres :
 *   essaim — pointeur vers le tableau contigu de N drones (tas)
 *   n      — nombre de drones
 *
 * Retour : ResultatCollision contenant les IDs et la distance minimale.
 *
 * Note : Cette fonction alloue et libère ses propres zones temporaires.
 */
static struct ResultatCollision detecter_collision(struct Drone *essaim, int n)
{
    struct ResultatCollision resultat;

    /* Vérification de sécurité : au moins 2 drones nécessaires */
    if (n < 2) {
        fprintf(stderr, "[ERREUR] Essaim insuffisant : %d drone(s).\n", n);
        resultat.id_drone_a = -1;
        resultat.id_drone_b = -1;
        resultat.distance   = FLT_MAX;
        return resultat;
    }

    /* ---- Allocation des zones temporaires ---- */
    /* Tampon pour le tri fusion */
    struct Drone *tampon = (struct Drone *)malloc(
        (size_t)n * sizeof(struct Drone));
    if (tampon == NULL) {
        fprintf(stderr, "[ERREUR CRITIQUE] Échec malloc tampon tri.\n");
        exit(EXIT_FAILURE);
    }

    /* Bande pour les drones proches du plan médian */
    struct Drone *bande = (struct Drone *)malloc(
        (size_t)n * sizeof(struct Drone));
    if (bande == NULL) {
        fprintf(stderr, "[ERREUR CRITIQUE] Échec malloc bande.\n");
        free(tampon);
        exit(EXIT_FAILURE);
    }

    /* ---- PHASE 1 : Tri global par coordonnée X ---- */
    /*
     * Pré-condition de l'algorithme Divide & Conquer :
     * l'essaim doit être ordonné selon l'axe de partitionnement (X).
     */
    tri_fusion_x(essaim, essaim + n - 1, tampon);

    /* ---- PHASE 2 : Lancement de la récursion ---- */
    resultat = paire_proche_recursif(essaim, essaim + n - 1, tampon, bande);

    /* ---- Libération de la RAM temporaire ---- */
    free(bande);
    free(tampon);

    return resultat;
}

/* =================== GÉNÉRATION DE L'ESSAIM (TEST) ===================== */

/*
 * initialiser_essaim — Peuple l'essaim avec des positions aléatoires.
 *
 * Simule les données capteurs radar en générant des coordonnées 3D
 * uniformément réparties dans un cube de ESPACE_MAX mètres de côté.
 *
 * Paramètres :
 *   essaim — pointeur vers la zone mémoire allouée
 *   n      — nombre de drones à initialiser
 *
 * ATTENTION : Navigation par arithmétique de pointeurs uniquement.
 */
static void initialiser_essaim(struct Drone *essaim, int n)
{
    int i;
    struct Drone *courant;   /* Pointeur de parcours */

    for (i = 0; i < n; i++) {
        courant = essaim + i;  /* Déplacement par arithmétique de pointeurs */

        courant->id = i;
        courant->x  = ((float)rand() / (float)RAND_MAX) * ESPACE_MAX;
        courant->y  = ((float)rand() / (float)RAND_MAX) * ESPACE_MAX;
        courant->z  = ((float)rand() / (float)RAND_MAX) * ESPACE_MAX;
    }
}


/* ========================= PROGRAMME PRINCIPAL ========================== */

int main(void)
{
    /* ---- En-tête du rapport ---- */
    printf("================================================================\n");
    printf("  SYSTEME DE COLLISION _ ESSAIM AUTONOME (UAV)\n");
    printf("  Module de Securite _ Detection de Paire Critique\n");
    printf("================================================================\n\n");

    /* ---- Initialisation du générateur pseudo-aléatoire ---- */
    srand((unsigned int)time(NULL));

    /*  VERROUILLAGE DE LA RAM — Allocation dynamique sur le TAS     */
    /*                                                                    */
    /*  Les N_DRONES drones sont alloués dans un SEUL bloc contigu        */
    /*  de mémoire via malloc. Cela garantit la localité spatiale         */
    /*  pour les accès cache du processeur embarqué.                      */
    struct Drone *essaim = (struct Drone *)malloc(
        (size_t)N_DRONES * sizeof(struct Drone));

    if (essaim == NULL) {
        fprintf(stderr,
            "[ERREUR CRITIQUE] Impossible d'allouer %d drones sur le tas.\n"
            "  Memoire requise : %lu octets.\n",
            N_DRONES,
            (unsigned long)(N_DRONES * sizeof(struct Drone)));
        return EXIT_FAILURE;
    }

    printf("[INFO] Allocation reussie : %d drones (%lu octets)\n",
           N_DRONES, (unsigned long)(N_DRONES * sizeof(struct Drone)));
    printf("[INFO] Adresse de base de l'essaim : %p\n", (void *)essaim);
    printf("[INFO] Taille d'un drone : %lu octets\n\n",
           (unsigned long)sizeof(struct Drone));

    /* ---- Génération des positions aléatoires ---- */
    initialiser_essaim(essaim, N_DRONES);

    /*  EXÉCUTION DE L'ALGORITHME DIVIDE & CONQUER                        */
    /*  Complexité : O(n log²n) vs O(n²) pour la force brute             */
    printf("[DETECTION] Lancement de l'algorithme Divide & Conquer...\n");

    clock_t chrono_debut = clock();
    struct ResultatCollision resultat = detecter_collision(essaim, N_DRONES);
    clock_t chrono_fin = clock();

    double temps_ms = ((double)(chrono_fin - chrono_debut) / CLOCKS_PER_SEC)
                      * 1000.0;

    /* ---- Rapport de détection ---- */
    printf("\n");
    printf("================================================================\n");
    printf("  RAPPORT DE DETECTION _ PAIRE CRITIQUE\n");
    printf("================================================================\n");
    printf("  Drone A (ID)    : #%05d\n", resultat.id_drone_a);
    printf("  Drone B (ID)    : #%05d\n", resultat.id_drone_b);
    printf("  Distance min    : %.6f metres\n", resultat.distance);
    printf("  Temps d'exec    : %.3f ms\n", temps_ms);
    printf("  Algorithme      : Divide & Conquer 3D _ O(n log^2 n)\n");
    printf("  Taille essaim   : %d drones\n", N_DRONES);
    printf("================================================================\n\n");

    /* ---- Localisation des drones critiques ---- */
    /*
     * Recherche des drones par ID dans l'essaim (le tri a modifié l'ordre).
     * Navigation par arithmétique de pointeurs.
     */
    {
        struct Drone *parcours;
        struct Drone *drone_a = NULL;
        struct Drone *drone_b = NULL;

        for (parcours = essaim; parcours < essaim + N_DRONES; parcours++) {
            if (parcours->id == resultat.id_drone_a) drone_a = parcours;
            if (parcours->id == resultat.id_drone_b) drone_b = parcours;
            if (drone_a != NULL && drone_b != NULL) break;
        }

        if (drone_a != NULL && drone_b != NULL) {
            printf("[LOCALISATION] Coordonnees des drones critiques :\n");
            printf("  Drone #%05d : (%.2f, %.2f, %.2f)\n",
                   drone_a->id, drone_a->x, drone_a->y, drone_a->z);
            printf("  Drone #%05d : (%.2f, %.2f, %.2f)\n",
                   drone_b->id, drone_b->x, drone_b->y, drone_b->z);
            printf("\n");
        }
    }

    /*  LIBÉRATION DE LA RAM — Nettoyage du tas                           */
    free(essaim);
    essaim = NULL;  /* Sécurité : invalidation du pointeur dangling */

    return EXIT_SUCCESS;
}
