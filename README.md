# cnfx-can

Petite bibliothèque de transport CAN pour les robots CNFX. Elle ne contient
**aucune définition de message applicatif**. Chaque dépôt de module possède ses
messages `CAN_STRUCT` et sa propre sémantique de nœud et de canal.

Le contrôleur stocke des entrées composées d'un identifiant CAN, d'un contexte,
d'un handler et d'une fonction d'appel typée. Un module enregistre les
identifiants qu'il traite. Le contrôleur n'a jamais besoin de connaître les
messages.

`make_id(library, message)` construit l'identifiant. La macro `CAN_STRUCT`
vérifie que le résultat tient sur 11 bits, que la structure fait au plus 8 octets
et qu'elle est trivialement copiable.

## Définir des messages

Les messages sont définis dans les dépôts de modules, pas dans celui-ci. Voici
un exemple d'en-tête de module.

```cpp
#include <cnfx_can/can_struct.h>

CAN_STRUCT(t_my_message, cnfx::can::make_id(2, 0),
  uint8_t node;
  uint16_t value;
);
```

`CAN_STRUCT` est le seul code lié aux messages dans ce dépôt.

## API du contrôleur

```cpp
namespace cnfx { namespace can {

class CanController {
 public:
#if defined(ARDUINO_ARCH_ESP32)
  bool begin(gpio_num_t rx_pin, gpio_num_t tx_pin);
#elif defined(ARDUINO_ARCH_STM32)
  bool begin();
#endif

  bool register_handler(uint32_t id, can_handler_t handler);

  template <typename Message>
  bool register_handler(void (*handler)(const Message&));

  template <typename Message, typename Context>
  bool register_handler(Context* context,
                        void (*handler)(Context*, const Message&));

  bool send(uint32_t id, const void* data, uint8_t len);

  template <typename Message>
  bool send(const Message& message);

  void poll();
};
}}
```

- `register_handler(id, fn)` ajoute un gestionnaire de trame brute. 32
  gestionnaires sont disponibles au maximum. Le même identifiant peut avoir
  plusieurs gestionnaires.
- `register_handler<Message>(fn)` est la version typée sans contexte. Le
  contrôleur vérifie la longueur de la trame, la copie dans `Message`, puis
  appelle `fn(const Message&)`.
- `register_handler<Message>(context, fn)` est la version typée avec contexte.
  Elle permet plusieurs instances du même module, par exemple plusieurs
  `LineSensor`, chacune recevant son propre pointeur.
- `poll()` vide la file de réception matérielle et appelle tous les
  gestionnaires dont l’identifiant correspond. Les identifiants inconnus, les
  trames RTR et les trames de plus de 8 octets sont ignorés. Sur ESP32, il
  vérifie aussi l’état TWAI. Après un bus-off, il lance
  `twai_initiate_recovery()`, puis `twai_start()` quand la récupération est
  terminée. Les compteurs `bus_off_count()`, `tx_error_count()`,
  `rx_error_count()`, `tx_failed_count()`, `rx_missed_count()`,
  `rx_overrun_count()`, `arb_lost_count()` et `bus_error_count()` sont exposés.
- `send(message)` copie la structure dans une trame avec `Message::ID`.
- `begin()` renvoie `false` si le périphérique ne peut pas démarrer. Aucun
  message n'est affiché.

La vérification de longueur et le `memcpy` se trouvent une seule fois dans
`TypedHandler<Message, Context>`, du côté de `cnfx-can`. Les modules enregistrent
seulement des fonctions de rappel typées.

## Adresse de nœud

`read_node_id(sel0, sel1, sel2)` lit trois broches en `INPUT_PULLUP`. Un cavalier
vers GND met un bit à 1, donc l'absence de cavalier donne le nœud 0. Définissez
`CNFX_NODE_ID` pour remplacer les broches (utile sur les cartes sans cavaliers
SEL).

## Allocation des identifiants CAN

`make_id(library, message)` construit l'identifiant à partir de deux champs.

| Bits | Champ | Largeur |
| --- | --- | --- |
| 10..6 | bibliothèque | 5 bits (0..31) |
| 5..0 | message | 6 bits (0..63) |

Chaque bibliothèque dispose de 64 identifiants de message (0..63).

| Identifiants CAN | Identifiants de bibliothèque | Propriétaire | Usage |
| --- | --- | --- | --- |
| `0x000`-`0x5FF` | 0..23 | Valrobotik | Modules Valrobotik |
| `0x600`-`0x7FF` | 24..31 | Équipes | Messages définis par les équipes |

### Affectation des bibliothèques

| Bibliothèque | Plage d'identifiants | Module | Messages publics |
| --- | --- | --- | --- |
| 0 | `0x000`-`0x03F` | Réservé à Valrobotik | réservé |
| 1 | `0x040`-`0x07F` | `cnfx-motor-lib` mouvement | 0 = commande moteur |
| 2 | `0x080`-`0x0BF` | `cnfx-line-sensor-lib` | 0 = valeur brute, 1 = configuration |
| 3..23 | `0x0C0`-`0x5FF` | Réservé à Valrobotik | réservé aux modules Valrobotik |
| 24..31 | `0x600`-`0x7FF` | Équipes | 64 identifiants de message |

## Plateformes

- Sur STM32, `STM32_CAN` utilise CAN1 (PA11/PA12) à 500 kbit/s. Le projet a
  besoin de `build_flags = -DHAL_CAN_MODULE_ENABLED` et de
  `pazi88/STM32_CAN@^1.2.2`.
- Sur ESP32, TWAI utilise `begin(rx_pin, tx_pin)` à 500 kbit/s.

Seul le CAN classique est pris en charge, avec 8 octets de données, sans CAN-FD
ni API 29 bits.

## Importation

```ini
lib_deps =
	https://github.com/Valrobotik/cnfx-can.git
```

Pour le développement local dans cet espace de travail, les projets
`cnfx-motor-lib` utilisent `symlink://../../../cnfx-can`.

## Ajouter un module

1. Choisissez un identifiant de bibliothèque dans le tableau d'allocation
   ci-dessus. Les modules Valrobotik utilisent 0..23. Les équipes utilisent
   24..31.
2. Dans le nouveau dépôt de module, définissez les messages `CAN_STRUCT`.
3. Enregistrez les gestionnaires dans le firmware du module avec
   `register_handler`.
4. Envoyez avec `can.send(message)`.
