<a id="grafos-3"></a>

# Grafos (3)

> Continuación de la hoja **Grafos** de la subwiki **Métodos Matemáticos**. Esta página comienza en el apartado **4.5** y reúne el resto del temario hasta el apartado **8.4**.

## ⬅️ Páginas anteriores

[Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

[Volver a la página 2 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))

---

<a id="indice-grafos-3"></a>

## 📑 Índice de esta tercera página

4. **Continuación de grafos aplicados a robótica**
   - [4.5. Grafos de conocimiento y grafos semánticos](#4-5-grafos-de-conocimiento-y-grafos-semanticos)

5. [Matemáticas para optimización en grafos](#5-matematicas-para-optimizacion-en-grafos)
   - [5.1. De grafos normales a grafos de restricciones](#5-1-de-grafos-normales-a-grafos-de-restricciones)
   - [5.2. Variables, mediciones, predicciones y errores](#5-2-variables-mediciones-predicciones-y-errores)
   - [5.3. Funciones de coste y mínimos cuadrados](#5-3-funciones-de-coste-y-minimos-cuadrados)
   - [5.4. Incertidumbre, covarianza y matriz de información](#5-4-incertidumbre-covarianza-y-matriz-de-informacion)
   - [5.5. Priors y anclaje del grafo](#5-5-priors-y-anclaje-del-grafo)
   - [5.6. Optimización no lineal](#5-6-optimizacion-no-lineal)
   - [5.7. Jacobianos y estructura dispersa](#5-7-jacobianos-y-estructura-dispersa)

6. [Graph SLAM y SLAM basado en grafos](#6-graph-slam-y-slam-basado-en-grafos)
   - [6.1. Introducción a SLAM](#6-1-introduccion-a-slam)
   - [6.2. Pose Graph SLAM](#6-2-pose-graph-slam)
   - [6.3. Loop closure o cierre de bucle](#6-3-loop-closure-o-cierre-de-bucle)
   - [6.4. Landmarks en SLAM](#6-4-landmarks-en-slam)
   - [6.5. Error de observación pose-landmark](#6-5-error-de-observacion-pose-landmark)
   - [6.6. Asociación de datos](#6-6-asociacion-de-datos)
   - [6.7. Funciones robustas](#6-7-funciones-robustas)
   - [6.8. SLAM multi-robot](#6-8-slam-multi-robot)

7. [Herramientas, ejercicios y proyecto final](#7-herramientas-ejercicios-y-proyecto-final)
   - [7.1. Librerías y herramientas de optimización de grafos](#7-1-librerias-y-herramientas-de-optimizacion-de-grafos)
   - [7.2. Ejemplos visuales y ejercicios básicos](#7-2-ejemplos-visuales-y-ejercicios-basicos)
   - [7.3. Proyecto final: Graph SLAM 2D guiado](#7-3-proyecto-final-graph-slam-2d-guiado)

8. [Resumen, códigos y conexiones](#8-resumen-codigos-y-conexiones)
   - [8.1. Ideas principales](#8-1-ideas-principales)
   - [8.2. Tabla de códigos y demos](#8-2-tabla-de-codigos-y-demos)
   - [8.3. Conexiones con otras páginas](#8-3-conexiones-con-otras-paginas)
   - [8.4. Posibles relaciones con otras disciplinas](#8-4-posibles-relaciones-con-otras-disciplinas)

---

<a id="4-5-grafos-de-conocimiento-y-grafos-semanticos"></a>

## 4.5. Grafos de conocimiento y grafos semánticos

Un robot no solo necesita conocer coordenadas, distancias o trayectorias. También debe representar **qué objetos existen**, **dónde se encuentran**, **qué propiedades tienen**, **cómo se relacionan entre sí** y **qué acciones pueden realizarse sobre ellos**.

Un grafo semántico permite expresar este conocimiento mediante entidades y relaciones:

- los vértices representan objetos, lugares, personas, robots, clases o conceptos;
- las aristas representan relaciones con significado;
- las etiquetas indican qué tipo de relación une a cada par de entidades;
- los atributos almacenan propiedades como color, tamaño, identificador o nivel de confianza;
- las consultas permiten recuperar información útil para percepción, razonamiento y planificación.

Por ejemplo:

```text
taza ──está_encima_de──> mesa
mesa ──está_en──> cocina
persona ──quiere──> taza
robot ──puede_agarrar──> taza
taza ──es_un──> recipiente
```

El grafo no se limita a almacenar datos aislados. Permite combinar hechos para responder preguntas como:

```text
¿Dónde está la taza que quiere la persona?
¿Qué objetos puede agarrar el robot?
¿Qué objetos hay en la cocina?
¿Qué acción debería ejecutarse para entregar la taza?
```

```mermaid
flowchart LR
    A["4.5. Grafos de conocimiento y grafos semánticos"]
    B["Entidades y relaciones"]
    C["Triples semánticas"]
    D["Percepción y actualización"]
    E["Consultas e inferencia"]
    F["Planificación de tareas e IA"]

    A --> B
    A --> C
    A --> D
    A --> E
    A --> F

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#45-grafos-de-conocimiento-y-grafos-semánticos"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#457-qué-representa-un-vértice"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#456-representación-mediante-triples"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4519-de-la-percepción-al-grafo"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4525-consultas-sobre-el-grafo"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4532-relación-con-la-planificación-de-tareas"
```

### 4.5.1. Idea central

Un robot percibe el mundo mediante sensores, pero los sensores producen medidas:

```text
imagen
nube de puntos
distancia
pose
detección
segmentación
```

Para actuar de forma inteligente, esas medidas deben convertirse en conocimiento interpretable.

Por ejemplo, una cámara puede detectar una región rectangular y clasificarla como «taza». Sin embargo, el robot también necesita saber:

- que se trata de un objeto concreto;
- que está sobre una mesa;
- que la mesa se encuentra en la cocina;
- que una persona quiere esa taza;
- que la taza puede agarrarse;
- que está limpia o sucia;
- que puede contener líquido;
- que no debe confundirse con otras tazas.

El grafo semántico organiza toda esa información alrededor de entidades y relaciones explícitas.

### 4.5.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. distinguir entre datos sensoriales y conocimiento semántico;
2. representar objetos, lugares y agentes mediante vértices;
3. representar relaciones mediante aristas dirigidas y etiquetadas;
4. interpretar una relación como una triple sujeto–predicado–objeto;
5. distinguir entre clases e instancias;
6. diferenciar atributos de relaciones;
7. representar relaciones espaciales, funcionales y sociales;
8. almacenar confianza, procedencia y tiempo;
9. actualizar el grafo cuando cambia el entorno;
10. realizar consultas mediante recorridos y patrones;
11. obtener nuevos hechos mediante reglas de inferencia;
12. relacionar percepción, planificación de tareas e inteligencia artificial.

### 4.5.3. Del mundo físico al mundo semántico

Una representación geométrica responde preguntas como:

```text
¿Dónde está el objeto?
¿Cuál es su pose?
¿A qué distancia se encuentra?
```

Una representación semántica responde preguntas como:

```text
¿Qué es el objeto?
¿Para qué sirve?
¿A quién pertenece?
¿Qué relación mantiene con otros objetos?
¿Qué puede hacer el robot con él?
```

Ambas representaciones son complementarias.

| Representación geométrica | Representación semántica |
|---|---|
| Coordenadas | Identidad |
| Distancias | Clases |
| Poses | Propiedades |
| Obstáculos | Funciones |
| Trayectorias | Relaciones |
| Colisiones | Contexto |
| Mapas métricos | Significado |

Un robot doméstico puede necesitar ambas:

```text
Semántica: la taza está sobre la mesa de la cocina
Geometría: la taza está en (x, y, z) respecto al mapa
```

### 4.5.4. Grafo semántico y grafo de conocimiento

Los términos están relacionados, aunque no siempre se utilizan exactamente igual.

Un **grafo semántico** destaca que las relaciones poseen un significado explícito:

```text
taza ──encima_de──> mesa
```

Un **grafo de conocimiento** suele incluir además:

- identificadores persistentes;
- clases y jerarquías;
- propiedades;
- procedencia;
- reglas;
- consultas;
- integración de múltiples fuentes;
- información temporal;
- mecanismos de inferencia.

En este apartado se utilizará una interpretación práctica:

> Un grafo de conocimiento robótico es un grafo semántico que almacena entidades del entorno, relaciones significativas y metadatos suficientes para consultar, actualizar y utilizar ese conocimiento.

### 4.5.5. Modelo formal

Un grafo semántico dirigido y etiquetado puede escribirse como:

\[
G=(V,E,\tau_V,\tau_E,A)
\]

donde:

- \(V\) es el conjunto de entidades;
- \(E\subseteq V\times V\) es el conjunto de relaciones;
- \(\tau_V\) asigna un tipo a cada vértice;
- \(\tau_E\) asigna una etiqueta semántica a cada arista;
- \(A\) contiene atributos y metadatos.

Ejemplo:

```text
V = {taza_1, mesa_1, cocina, robot, persona_1}
```

```text
E = {
    taza_1 → mesa_1,
    mesa_1 → cocina,
    persona_1 → taza_1,
    robot → taza_1
}
```

Las etiquetas aclaran el significado:

```text
taza_1 ──encima_de──> mesa_1
mesa_1 ──está_en──> cocina
persona_1 ──quiere──> taza_1
robot ──puede_agarrar──> taza_1
```

### 4.5.6. Representación mediante triples

Una relación semántica puede representarse como una triple:

\[
(\text{sujeto},\text{predicado},\text{objeto})
\]

Por ejemplo:

```text
(taza_1, encima_de, mesa_1)
```

donde:

- `taza_1` es el sujeto;
- `encima_de` es el predicado;
- `mesa_1` es el objeto de la relación.

Otros ejemplos:

```text
(mesa_1, está_en, cocina)
(persona_1, quiere, taza_1)
(robot, puede_agarrar, taza_1)
(taza_1, es_un, recipiente)
```

Las triples permiten representar conocimiento de forma legible, modular y fácil de consultar.

### 4.5.7. Qué representa un vértice

Un vértice puede representar:

- un objeto físico;
- un lugar;
- una persona;
- un robot;
- una clase;
- una categoría;
- una acción;
- una capacidad;
- un estado;
- una observación;
- una misión;
- un concepto abstracto.

Ejemplos de objetos:

```text
taza_1
mesa_1
botella_2
puerta_1
```

Ejemplos de lugares:

```text
cocina
salón
zona_de_carga
estantería_A
```

Ejemplos de agentes:

```text
robot_1
persona_1
operador
```

Ejemplos de clases:

```text
Taza
Recipiente
Mueble
Habitación
RobotMóvil
```

### 4.5.8. Qué representa una arista

Una arista representa una relación entre dos entidades.

Puede expresar:

- posición relativa;
- pertenencia;
- contención;
- proximidad;
- conexión;
- clasificación;
- composición;
- propiedad;
- capacidad;
- intención;
- posesión;
- interacción;
- dependencia;
- observación;
- causalidad.

Ejemplos:

```text
taza_1 ──encima_de──> mesa_1
mesa_1 ──está_en──> cocina
robot_1 ──observa──> taza_1
persona_1 ──quiere──> taza_1
taza_1 ──pertenece_a──> persona_1
robot_1 ──puede_agarrar──> taza_1
```

El nombre de la relación debe ser preciso y mantener una dirección consistente.

### 4.5.9. Grafo dirigido, etiquetado y posiblemente múltiple

Las relaciones semánticas suelen ser dirigidas.

```text
taza_1 ──encima_de──> mesa_1
```

no significa lo mismo que:

```text
mesa_1 ──encima_de──> taza_1
```

Además, dos entidades pueden mantener varias relaciones simultáneas:

```text
taza_1 ──encima_de──> mesa_1
taza_1 ──está_en──> cocina
taza_1 ──cerca_de──> robot_1
```

Por ello, un modelo práctico puede utilizar un multigrafo dirigido:

```python
nx.MultiDiGraph()
```

Esto permite almacenar varias aristas con etiquetas distintas entre el mismo par de vértices.

### 4.5.10. Clases e instancias

Una **clase** describe un tipo general:

```text
Taza
Mesa
Habitación
Persona
Robot
```

Una **instancia** representa una entidad concreta:

```text
taza_1
mesa_cocina
cocina
persona_ana
robot_asistente
```

La relación `es_un` conecta una instancia con su clase:

```text
taza_1 ──es_un──> Taza
mesa_cocina ──es_un──> Mesa
robot_asistente ──es_un──> Robot
```

Esta distinción permite preguntar:

```text
¿Qué entidades son tazas?
¿Qué objetos pertenecen a la clase Recipiente?
¿Qué robots tienen capacidad de manipulación?
```

### 4.5.11. Jerarquías semánticas

Las clases pueden organizarse mediante relaciones de especialización.

```text
Taza ──subclase_de──> Recipiente
Recipiente ──subclase_de──> Objeto
Mesa ──subclase_de──> Mueble
Mueble ──subclase_de──> Objeto
```

Si:

```text
taza_1 ──es_un──> Taza
Taza ──subclase_de──> Recipiente
```

puede inferirse:

```text
taza_1 ──es_un──> Recipiente
```

La jerarquía evita repetir manualmente todas las categorías generales.

### 4.5.12. Relaciones de composición

Las relaciones de composición describen que una entidad forma parte de otra.

```text
asa_taza_1 ──parte_de──> taza_1
cajón_1 ──parte_de──> mesa_1
rueda_izquierda ──parte_de──> robot_1
```

Debe distinguirse entre:

- `parte_de`;
- `contenido_en`;
- `encima_de`;
- `pertenece_a`.

Por ejemplo, una taza sobre una mesa no forma parte de la mesa.

### 4.5.13. Relaciones espaciales

Las relaciones espaciales expresan la posición cualitativa entre entidades:

```text
encima_de
debajo_de
dentro_de
fuera_de
delante_de
detrás_de
a_la_izquierda_de
a_la_derecha_de
cerca_de
lejos_de
junto_a
```

Estas relaciones pueden obtenerse a partir de medidas geométricas.

Por ejemplo:

```text
z_taza > z_mesa
distancia(taza, mesa) < umbral
```

puede producir:

```text
taza_1 ──encima_de──> mesa_1
```

La relación semántica resume una condición geométrica más compleja.

### 4.5.14. Contención y soporte

En robótica doméstica son especialmente útiles:

```text
está_en
dentro_de
encima_de
soportado_por
```

Ejemplo:

```text
taza_1 ──encima_de──> mesa_1
mesa_1 ──está_en──> cocina
```

A partir de ambas relaciones puede deducirse que la taza está en la cocina, siempre que la regla utilizada sea válida para ese modelo.

No todas las relaciones espaciales deben propagarse automáticamente. Por ejemplo, que una cuchara esté cerca de una taza y la taza esté cerca de una mesa no garantiza que la cuchara esté cerca de la mesa bajo cualquier umbral.

### 4.5.15. Relaciones funcionales

Las relaciones funcionales indican para qué sirve una entidad o qué acciones admite.

```text
taza_1 ──puede_contener──> líquido
mesa_1 ──puede_soportar──> objeto
puerta_1 ──puede_abrirse_con──> manilla
```

También pueden vincular agentes y objetos:

```text
robot_1 ──puede_agarrar──> taza_1
robot_1 ──puede_empujar──> caja_1
persona_1 ──puede_utilizar──> taza_1
```

Estas relaciones resultan útiles para seleccionar acciones durante la planificación.

### 4.5.16. Agentes, deseos e intenciones

El grafo puede representar relaciones sociales o de intención:

```text
persona_1 ──quiere──> taza_1
persona_1 ──se_encuentra_en──> salón
robot_1 ──asiste_a──> persona_1
```

Una misión podría derivarse de estas relaciones:

```text
persona_1 quiere taza_1
taza_1 está en cocina
robot_1 puede agarrar taza_1
```

Por tanto:

```text
robot_1 debe entregar taza_1 a persona_1
```

La última afirmación no debe añadirse sin una regla o un planificador que justifique la decisión.

### 4.5.17. Atributos y relaciones

No toda información necesita convertirse en una arista.

Un atributo puede almacenarse dentro del vértice:

```python
{
    "color": "rojo",
    "material": "cerámica",
    "confianza": 0.94,
}
```

Una relación conecta entidades:

```text
taza_1 ──encima_de──> mesa_1
```

Una regla práctica:

- utilizar atributos para valores simples;
- utilizar aristas cuando el valor sea otra entidad relevante;
- utilizar un vértice adicional cuando el valor necesite identidad, relaciones o metadatos propios.

Por ejemplo, `color="rojo"` puede ser un atributo. Sin embargo, si se desea razonar sobre colores, `Rojo` puede modelarse como una entidad.

### 4.5.18. Identidad persistente de los objetos

El robot puede observar una taza en distintos instantes.

Las detecciones:

```text
detección_17
detección_25
detección_31
```

podrían corresponder al mismo objeto físico:

```text
taza_1
```

El sistema necesita resolver la asociación de identidad mediante:

- posición;
- apariencia;
- clase;
- tamaño;
- color;
- descriptor visual;
- historial de movimiento;
- contexto.

Sin identidad persistente, el grafo acumularía duplicados y produciría razonamientos incorrectos.

### 4.5.19. De la percepción al grafo

Una posible cadena de procesamiento es:

```text
Cámara o sensor
        ↓
Detección
        ↓
Clasificación
        ↓
Estimación de pose
        ↓
Asociación con una entidad existente
        ↓
Actualización del grafo
```

Por ejemplo, OpenCV o un detector de objetos puede producir:

```text
clase = taza
confianza = 0.94
caja = (...)
posición = (...)
```

El módulo semántico transforma esa observación en:

```text
taza_1 ──es_un──> Taza
taza_1 ──encima_de──> mesa_1
taza_1 ──observada_por──> cámara_frontal
```

### 4.5.20. Incertidumbre y confianza

La percepción no es perfecta.

Una relación puede almacenar:

```python
{
    "confidence": 0.82,
    "source": "camera_front",
    "timestamp": 125.4,
}
```

Ejemplo:

```text
taza_1 ──encima_de [confianza=0.82]──> mesa_1
```

El robot puede utilizar umbrales:

```text
confianza alta: utilizar directamente
confianza media: solicitar una nueva observación
confianza baja: no activar una tarea crítica
```

La confianza no sustituye a la validación física cuando la seguridad es importante.

### 4.5.21. Procedencia del conocimiento

Un hecho puede proceder de:

- una cámara;
- un lidar;
- una base de datos;
- una persona;
- otro robot;
- una regla de inferencia;
- un planificador;
- una observación anterior.

Conviene almacenar la procedencia:

```text
fuente
instante
sensor
algoritmo
versión
nivel de confianza
```

Dos fuentes pueden discrepar:

```text
cámara: taza_1 está sobre mesa_1
persona: taza_1 está dentro del armario
```

El sistema debe decidir cuál es más reciente o fiable.

### 4.5.22. Actualización del grafo

El entorno cambia:

- un objeto se mueve;
- una puerta se abre;
- una persona cambia de habitación;
- una taza se introduce en un armario;
- el robot agarra un objeto;
- una observación anterior deja de ser válida.

La actualización debe:

1. localizar la entidad;
2. comprobar si ya existe;
3. retirar o invalidar relaciones incompatibles;
4. añadir nuevas relaciones;
5. actualizar atributos;
6. conservar el historial si es necesario;
7. registrar la fuente y el instante.

Ejemplo:

```text
Antes:
taza_1 ──encima_de──> mesa_1

Después del agarre:
robot_1 ──sostiene──> taza_1
```

La relación anterior debería eliminarse o marcarse como pasada.

### 4.5.23. Conocimiento temporal

Un hecho puede ser verdadero solo durante un intervalo.

```text
taza_1 está_encima_de mesa_1 desde t=10 hasta t=42
robot_1 sostiene taza_1 desde t=42
```

Puede almacenarse:

- instante de creación;
- instante de última observación;
- intervalo de validez;
- estado actual o histórico;
- caducidad.

Esto permite responder:

```text
¿Dónde estaba la taza antes de que el robot la agarrara?
¿Cuándo se observó por última vez?
¿Qué relaciones siguen vigentes?
```

### 4.5.24. Mundo abierto y mundo cerrado

En una interpretación de **mundo cerrado**, lo que no aparece en el grafo se considera falso.

```text
No existe la relación robot_1 puede_agarrar caja_1
→ el robot no puede agarrarla
```

En una interpretación de **mundo abierto**, la ausencia significa que no se conoce la respuesta.

```text
No existe la relación
→ puede ser falso o simplemente desconocido
```

Los grafos de conocimiento suelen beneficiarse de distinguir:

```text
verdadero
falso
desconocido
```

Esta diferencia es importante cuando la percepción es incompleta.

### 4.5.25. Consultas sobre el grafo

Una consulta busca entidades o patrones.

Ejemplos:

```text
¿Qué objetos están en la cocina?
¿Qué objetos quiere la persona?
¿Qué objetos puede agarrar el robot?
¿Qué recipientes están sobre una mesa?
```

Una consulta puede convertirse en una búsqueda de patrones:

```text
?objeto ──está_en──> cocina
```

o:

```text
persona_1 ──quiere──> ?objeto
robot_1 ──puede_agarrar──> ?objeto
```

La segunda consulta busca objetos que la persona quiere y que el robot puede agarrar.

### 4.5.26. Vecindad semántica

Los vecinos de un vértice describen su contexto inmediato.

Para `taza_1` podrían aparecer:

```text
Taza
mesa_1
cocina
persona_1
robot_1
cerámica
```

Cada vecino puede estar conectado mediante una relación distinta.

La vecindad permite construir una descripción:

> `taza_1` es una taza de cerámica, está sobre `mesa_1`, se encuentra en la cocina, es deseada por `persona_1` y puede ser agarrada por `robot_1`.

### 4.5.27. Caminos semánticos

Un camino conecta hechos relacionados.

Ejemplo:

```text
robot_1
  ──está_en──> salón
  <──está_en── persona_1
  ──quiere──> taza_1
  ──encima_de──> mesa_1
  ──está_en──> cocina
```

Los caminos permiten responder preguntas indirectas:

```text
¿En qué habitación está el objeto que quiere la persona?
```

No todos los caminos tienen el mismo significado. Las etiquetas deben considerarse durante la consulta.

### 4.5.28. Inferencia

La inferencia añade conocimiento derivado a partir de hechos existentes.

Ejemplo:

```text
taza_1 encima_de mesa_1
mesa_1 está_en cocina
```

Regla:

```text
si X está encima de Y
y Y está en Z
entonces X está en Z
```

Resultado:

```text
taza_1 está_en cocina
```

El hecho derivado debe distinguirse de una observación directa y registrar qué regla lo produjo.

### 4.5.29. Relaciones transitivas y no transitivas

Una relación transitiva cumple:

\[
aRb \land bRc \Rightarrow aRc
\]

Ejemplo aproximado:

```text
asa_1 parte_de taza_1
taza_1 parte_de conjunto_1
```

Puede inferirse:

```text
asa_1 parte_de conjunto_1
```

Sin embargo, `cerca_de` no suele ser transitiva:

```text
A cerca_de B
B cerca_de C
```

no garantiza:

```text
A cerca_de C
```

Las reglas deben definirse según el significado real de cada relación.

### 4.5.30. Reglas semánticas

Una regla puede escribirse como:

```text
condiciones → conclusión
```

Ejemplo:

```text
X es_un Taza
Taza subclase_de Recipiente
→ X es_un Recipiente
```

Otro ejemplo:

```text
persona P quiere objeto O
robot R puede_agarrar O
O está_en lugar L
→ crear objetivo entregar(O, P)
```

La segunda regla mezcla conocimiento y planificación. Debe utilizarse con comprobaciones adicionales de seguridad, disponibilidad y permisos.

### 4.5.31. Consistencia del conocimiento

Un grafo puede contener contradicciones:

```text
taza_1 está_en cocina
taza_1 está_en dormitorio
```

Esto puede ser posible si:

- las observaciones tienen instantes distintos;
- una relación está desactualizada;
- existen dos fuentes;
- el objeto se encuentra en una zona compartida;
- la identidad se ha asociado incorrectamente.

La validación debe comprobar:

- relaciones incompatibles;
- clases contradictorias;
- duplicados;
- ciclos semánticos no permitidos;
- entidades sin identificador;
- referencias a entidades inexistentes;
- hechos caducados;
- valores fuera de rango.

### 4.5.32. Relación con la planificación de tareas

El grafo de conocimiento describe el mundo. El grafo de tareas describe qué debe hacer el robot.

Ejemplo:

```text
Conocimiento:
persona_1 quiere taza_1
taza_1 está en cocina
robot_1 puede agarrar taza_1
persona_1 está en salón
```

El planificador puede generar:

```text
ir a cocina
detectar taza_1
acercarse
agarrar taza_1
ir a salón
entregar taza_1
```

La planificación utiliza el conocimiento para:

- seleccionar objetivos;
- comprobar precondiciones;
- elegir objetos;
- localizar lugares;
- determinar capacidades;
- verificar resultados.

### 4.5.33. Ejemplo de robot doméstico

Supongamos un entorno con:

```text
robot_1
persona_1
taza_1
mesa_cocina
cocina
salón
```

Relaciones iniciales:

```text
taza_1 es_un Taza
taza_1 encima_de mesa_cocina
mesa_cocina está_en cocina
persona_1 está_en salón
persona_1 quiere taza_1
robot_1 puede_agarrar taza_1
```

Consulta:

```text
¿Qué objeto quiere persona_1?
```

Resultado:

```text
taza_1
```

Consulta:

```text
¿Dónde se encuentra taza_1?
```

Razonamiento:

```text
taza_1 encima_de mesa_cocina
mesa_cocina está_en cocina
```

Resultado:

```text
cocina
```

Este conocimiento puede activar una misión de recogida y entrega.

### 4.5.34. Anclaje o grounding

Una entidad simbólica debe estar conectada con el mundo físico.

```text
taza_1
```

no debe ser solo una palabra. Debe relacionarse con:

- una detección;
- una pose;
- un marco de referencia;
- una geometría;
- un identificador de seguimiento;
- una nube de puntos;
- una región de imagen.

Ejemplo:

```text
taza_1 ──tiene_pose──> pose_84
taza_1 ──observada_en──> detección_251
```

El anclaje permite que una consulta semántica termine en una acción física.

### 4.5.35. Lenguaje natural y grafos semánticos

Una instrucción humana puede transformarse en relaciones y objetivos.

Frase:

```text
Tráeme la taza roja de la cocina.
```

Información extraída:

```text
tipo = taza
color = rojo
lugar = cocina
acción = traer
destinatario = persona que habla
```

Consulta al grafo:

```text
?objeto es_un Taza
?objeto color rojo
?objeto está_en cocina
```

Después se crea una misión para el objeto que satisfaga el patrón.

El sistema debe manejar ambigüedades:

```text
hay dos tazas rojas
la taza no se ha observado recientemente
el objeto no puede agarrarse
```

### 4.5.36. Relación con OpenCV y percepción

OpenCV y otros sistemas de visión pueden proporcionar:

- detecciones;
- contornos;
- descriptores;
- seguimiento;
- estimación de pose;
- segmentación;
- relaciones geométricas.

El grafo semántico añade contexto:

```text
detección visual
        ↓
entidad persistente
        ↓
clase y propiedades
        ↓
relaciones con lugares y objetos
        ↓
uso en consultas y planificación
```

La percepción responde «qué se ha observado». El grafo intenta mantener «qué se sabe actualmente».

### 4.5.37. Mapas semánticos

Un mapa semántico combina geometría y significado.

Puede contener:

```text
cocina
salón
puerta
mesa
taza
zona transitable
zona de manipulación
```

Las relaciones topológicas pueden coexistir con las semánticas:

```text
cocina conectada_con pasillo
pasillo conectado_con salón
mesa_cocina está_en cocina
taza_1 encima_de mesa_cocina
```

El robot puede preguntar:

```text
¿Cómo llegar a la habitación que contiene la taza?
```

La consulta semántica encuentra la habitación y el grafo de navegación calcula el camino.

### 4.5.38. Integración futura con ROS 2

Una arquitectura futura podría separar:

```text
Nodos de percepción
        ↓
Gestor del grafo de conocimiento
        ↓
Servicio de consultas
        ↓
Planificador de tareas
        ↓
ROS 2 Actions y controladores
```

Los nodos de percepción publicarían observaciones. El gestor:

- asociaría identidades;
- actualizaría entidades;
- añadiría relaciones;
- retiraría hechos caducados;
- respondería consultas.

El planificador utilizaría el grafo sin necesitar conocer todos los detalles internos de los sensores.

### 4.5.39. RDF, OWL y SPARQL

En sistemas semánticos más formales pueden utilizarse tecnologías como:

- RDF para representar triples;
- OWL para definir ontologías y restricciones;
- SPARQL para consultar patrones.

La idea básica sigue siendo:

```text
sujeto ──predicado──> objeto
```

Para este temario no es necesario implementar inicialmente un sistema completo de web semántica. Un grafo de NetworkX permite explicar los conceptos fundamentales de forma visual y accesible.

### 4.5.40. Grafos de propiedades

Un grafo de propiedades almacena:

- atributos en los vértices;
- atributos en las aristas;
- etiquetas de tipo;
- relaciones dirigidas.

Ejemplo conceptual:

```python
grafo.add_node(
    "taza_1",
    tipo="objeto",
    clase="Taza",
    color="rojo",
)

grafo.add_edge(
    "taza_1",
    "mesa_1",
    relacion="encima_de",
    confianza=0.92,
)
```

Este modelo resulta natural para un ejemplo educativo en Python.

### 4.5.41. Representaciones aprendidas

En aplicaciones avanzadas, los vértices y relaciones pueden transformarse en vectores numéricos.

Estas representaciones pueden utilizarse para:

- recomendar relaciones probables;
- detectar entidades similares;
- completar enlaces ausentes;
- clasificar objetos;
- recuperar información aproximada.

Sin embargo, una predicción aprendida no debe confundirse con un hecho observado. Debe conservar:

- puntuación;
- procedencia;
- modelo utilizado;
- estado de validación.

### 4.5.42. Errores comunes

#### Confundir detecciones con objetos persistentes

Varias detecciones pueden pertenecer a la misma entidad.

#### Utilizar nombres ambiguos

`taza` no identifica una taza concreta. Es preferible `taza_1`.

#### No etiquetar las aristas

Una flecha sin relación semántica no explica qué significa.

#### Mezclar clases e instancias

`Taza` y `taza_1` cumplen funciones distintas.

#### Convertir todo en atributos

Las entidades relacionadas deberían conectarse mediante aristas.

#### Convertir todo en vértices

Los valores simples pueden almacenarse como atributos.

#### Ignorar el tiempo

Una relación antigua puede dejar de ser válida.

#### Ignorar la confianza

La percepción puede producir falsos positivos.

#### Aplicar inferencias no válidas

No todas las relaciones son transitivas.

#### No registrar la procedencia

Sin fuente no puede resolverse qué observación es más fiable.

#### No eliminar relaciones incompatibles

Un objeto movido no debe permanecer simultáneamente en su ubicación anterior.

#### Confundir ausencia con falsedad

En un mundo abierto, lo desconocido no es necesariamente falso.

### 4.5.43. Criterios para construir un buen grafo semántico

Un grafo útil debería cumplir:

1. **identidad estable:** cada entidad tiene un identificador persistente;
2. **tipos claros:** objetos, lugares, agentes y clases se distinguen;
3. **relaciones etiquetadas:** cada arista expresa un significado concreto;
4. **dirección consistente:** las relaciones se utilizan siempre con el mismo sentido;
5. **atributos adecuados:** los valores simples no complican innecesariamente el grafo;
6. **procedencia registrada:** cada hecho indica de dónde procede;
7. **tiempo explícito:** puede determinarse si un hecho sigue vigente;
8. **confianza disponible:** las observaciones inciertas se diferencian;
9. **actualización controlada:** se retiran o invalidan hechos antiguos;
10. **reglas justificadas:** las inferencias respetan el significado de las relaciones;
11. **consultas útiles:** el grafo responde preguntas relevantes para el robot;
12. **conexión con el mundo:** las entidades simbólicas se vinculan con poses y observaciones;
13. **separación de responsabilidades:** percepción, conocimiento, planificación y control no se mezclan;
14. **validación estructural:** se detectan duplicados, referencias rotas y contradicciones.

### 4.5.44. Preguntas de comprobación

1. ¿Qué representa un vértice en un grafo semántico?
2. ¿Qué representa una arista etiquetada?
3. ¿Qué es una triple sujeto–predicado–objeto?
4. ¿Qué diferencia existe entre una clase y una instancia?
5. ¿Cuándo conviene utilizar un atributo?
6. ¿Cuándo conviene utilizar una relación?
7. ¿Por qué es importante mantener la identidad persistente?
8. ¿Qué información puede almacenar la confianza?
9. ¿Qué significa la procedencia de un hecho?
10. ¿Por qué deben almacenarse marcas temporales?
11. ¿Qué diferencia existe entre mundo abierto y mundo cerrado?
12. ¿Cómo puede consultarse qué objetos están en una habitación?
13. ¿Qué es una inferencia?
14. ¿Por qué `cerca_de` no debería considerarse transitiva?
15. ¿Cómo se conecta el grafo de conocimiento con la planificación de tareas?
16. ¿Qué aporta un mapa semántico respecto a un mapa exclusivamente métrico?
17. ¿Cómo puede una detección de OpenCV terminar convertida en una entidad?
18. ¿Qué problemas aparecen cuando dos sensores proporcionan hechos contradictorios?

---

### 4.5.45. Código del apartado

`<05_grafo_conocimiento_robot.py>: se hará más adelante cuando se cree el código del apartado.`

El futuro script deberá crear un grafo semántico dirigido y etiquetado para un entorno doméstico.

Deberá incluir entidades como:

```text
robot_1
persona_1
taza_1
mesa_1
cocina
salón
Taza
Recipiente
Mueble
```

También deberá incluir relaciones como:

```text
es_un
subclase_de
está_en
encima_de
quiere
puede_agarrar
observa
sostiene
```

El programa deberá:

1. crear las entidades;
2. añadir tipos y atributos;
3. construir relaciones etiquetadas;
4. validar identificadores y referencias;
5. realizar consultas por patrones;
6. recorrer caminos semánticos;
7. aplicar reglas de inferencia sencillas;
8. actualizar una relación cuando el robot agarre la taza;
9. distinguir hechos observados e inferidos;
10. mostrar la procedencia y la confianza;
11. validar que las consultas produzcan resultados deterministas.

Hasta que se cree el código, este subapartado permanecerá como marcador.

---

### 4.5.46. Resultado visual

`<05_grafo_conocimiento_robot.png>: se hará más adelante cuando se cree el código del apartado.`

La futura imagen deberá mostrar:

- objetos;
- lugares;
- agentes;
- clases;
- relaciones espaciales;
- relaciones funcionales;
- etiquetas de las aristas;
- atributos principales;
- hechos observados;
- hechos inferidos;
- la consulta activa;
- el resultado obtenido.

El grafo deberá incluir como mínimo:

```text
taza
mesa
cocina
robot
persona
```

y relaciones como:

```text
está_en
encima_de
quiere
puede_agarrar
```

Una posible leyenda será:

| Elemento | Significado |
|---|---|
| Azul | Objeto |
| Verde | Lugar |
| Naranja | Agente |
| Morado | Clase o concepto |
| Gris | Propiedad auxiliar |
| Línea continua | Hecho observado |
| Línea discontinua | Hecho inferido |
| Borde rojo | Entidad activa en la consulta |
| Arista resaltada | Relación utilizada para responder |

La imagen deberá poder entenderse sin reproducir el vídeo.

---

### 4.5.47. Vídeo o demostración visual

`<Vídeo del grafo semántico>: se hará más adelante si se crea la animación opcional del apartado.`

La futura animación podrá mostrar:

1. la aparición de las entidades;
2. la clasificación de objetos y lugares;
3. la creación progresiva de relaciones;
4. la observación de la taza;
5. su asociación con una identidad persistente;
6. la relación `encima_de` con la mesa;
7. la deducción de que la taza está en la cocina;
8. la consulta sobre el objeto que quiere la persona;
9. la comprobación de que el robot puede agarrarlo;
10. la actualización del grafo cuando el robot sostiene la taza;
11. la retirada de la relación espacial anterior;
12. la consulta final y el resumen del conocimiento.

```text
INSERTAR VÍDEO DE LA CONSTRUCCIÓN, CONSULTA Y ACTUALIZACIÓN DEL GRAFO SEMÁNTICO AQUÍ
```

El vídeo será opcional, pero permitirá explicar mejor que el grafo de conocimiento cambia a medida que el robot percibe y actúa.

---

### 4.5.48. Resumen rápido

- Un grafo semántico representa entidades y relaciones con significado.
- Los vértices pueden ser objetos, lugares, agentes, clases o conceptos.
- Las aristas dirigidas y etiquetadas expresan relaciones.
- Una relación puede escribirse como una triple sujeto–predicado–objeto.
- Las clases describen categorías y las instancias representan entidades concretas.
- Los atributos almacenan valores simples.
- Las aristas conectan entidades relevantes.
- La percepción crea observaciones que deben asociarse con identidades persistentes.
- La confianza, la procedencia y el tiempo ayudan a interpretar los hechos.
- El grafo debe actualizarse cuando cambia el entorno.
- Las consultas buscan entidades, relaciones y patrones.
- Las inferencias generan hechos derivados mediante reglas.
- No todas las relaciones son transitivas.
- El grafo de conocimiento aporta información al planificador de tareas.
- Los mapas semánticos combinan geometría, topología y significado.
- OpenCV y otros sistemas de percepción pueden alimentar el grafo.
- ROS 2 puede conectar percepción, conocimiento, planificación y ejecución.

---

### 4.5.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Permite interpretar entidades como vértices y relaciones como aristas |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Introduce grafos dirigidos, etiquetados, ponderados y multigrafos |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Ayuda a interpretar caminos semánticos, vecindades y componentes |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Explica cómo almacenar atributos, etiquetas, diccionarios y listas de adyacencia |
| [3.1. BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#31-búsqueda-en-anchura-bfs) | Puede utilizarse para explorar entidades cercanas o relaciones por niveles |
| [3.2. DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#32-búsqueda-en-profundidad-dfs) | Permite recorrer cadenas semánticas y analizar subgrafos |
| [3.9. Centralidad, PageRank y comunidades](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#39-centralidad-pagerank-y-detección-de-comunidades) | Permite identificar entidades importantes, grupos y relaciones estructurales |
| [4.1. Por qué los grafos son importantes en robótica](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#41-por-qué-los-grafos-son-importantes-en-robótica) | Sitúa los grafos semánticos dentro de las representaciones robóticas |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación) | Un lugar obtenido mediante una consulta semántica puede convertirse en objetivo de navegación |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento) | Las relaciones `puede_agarrar` o `alcanzable` pueden depender de la geometría y las colisiones |
| [4.4. Grafos para planificación de tareas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#44-grafos-para-planificación-de-tareas) | El planificador utiliza el conocimiento para seleccionar acciones, objetos y lugares |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#61-introducción-a-slam) | Los mapas semánticos pueden asociar conocimiento a poses y elementos del mapa |
| [7.1. Librerías y herramientas de optimización de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#71-librerías-y-herramientas-de-optimización-de-grafos) | Presenta herramientas para construir, consultar, visualizar y optimizar grafos |

---

### 4.5.50. Siguiente lectura recomendada

Después de estudiar cómo un robot representa objetos, lugares, personas y relaciones semánticas, las siguientes lecturas recomendadas son:

1. [5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#51-de-grafos-normales-a-grafos-de-restricciones)  
   Para comprender cómo pasar de relaciones descriptivas a restricciones matemáticas entre variables.

2. [5.2. Optimización en grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#52-optimización-en-grafos)  
   Para estudiar cómo ajustar variables del grafo cuando las observaciones contienen ruido o contradicciones.

3. [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#61-introducción-a-slam)  
   Para conectar el conocimiento semántico con mapas, poses, landmarks y observaciones.

4. [6.2. Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#62-graph-slam)  
   Para analizar cómo las poses y restricciones geométricas se representan y optimizan mediante grafos.

> **Idea de continuidad:**  
> Los apartados 4.1–4.5 han mostrado grafos que representan navegación, movimiento, tareas y conocimiento. El siguiente bloque estudia grafos cuyas aristas no solo describen relaciones, sino que introducen restricciones matemáticas que deben satisfacerse u optimizarse.

---

<a id="5-matematicas-para-optimizacion-en-grafos"></a>

# 5. Matemáticas para optimización en grafos

> **Estado:** apartado preparado para su desarrollo.

Base matemática para formular y resolver grafos de restricciones y problemas de estimación.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="5-1-de-grafos-normales-a-grafos-de-restricciones"></a>

## 5.1. De grafos normales a grafos de restricciones

> **Estado:** apartado preparado para su desarrollo.

Explicará cómo nodos y aristas pasan a representar variables y restricciones matemáticas.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="5-2-variables-mediciones-predicciones-y-errores"></a>

## 5.2. Variables, mediciones, predicciones y errores

> **Estado:** apartado preparado para su desarrollo.

Definirá las cantidades estimadas, las observaciones disponibles y los residuos entre predicción y medida.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="5-3-funciones-de-coste-y-minimos-cuadrados"></a>

## 5.3. Funciones de coste y mínimos cuadrados

> **Estado:** apartado preparado para su desarrollo.

Mostrará cómo combinar errores en una función objetivo y minimizarla mediante mínimos cuadrados.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="5-4-incertidumbre-covarianza-y-matriz-de-informacion"></a>

## 5.4. Incertidumbre, covarianza y matriz de información

> **Estado:** apartado preparado para su desarrollo.

Relacionará la confianza de las mediciones con matrices de covarianza e información.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="5-5-priors-y-anclaje-del-grafo"></a>

## 5.5. Priors y anclaje del grafo

> **Estado:** apartado preparado para su desarrollo.

Explicará por qué algunas variables deben fijarse o recibir información previa para eliminar ambigüedades.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="5-6-optimizacion-no-lineal"></a>

## 5.6. Optimización no lineal

> **Estado:** apartado preparado para su desarrollo.

Introducirá la linealización iterativa y métodos habituales para resolver funciones de coste no lineales.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="5-7-jacobianos-y-estructura-dispersa"></a>

## 5.7. Jacobianos y estructura dispersa

> **Estado:** apartado preparado para su desarrollo.

Estudiará derivadas, bloques jacobianos y la estructura dispersa que permite optimizar grafos grandes.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-graph-slam-y-slam-basado-en-grafos"></a>

# 6. Graph SLAM y SLAM basado en grafos

> **Estado:** apartado preparado para su desarrollo.

Aplicación de grafos de restricciones a la estimación conjunta de trayectoria y mapa.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-1-introduccion-a-slam"></a>

## 6.1. Introducción a SLAM

> **Estado:** apartado preparado para su desarrollo.

Presentará el problema de localizar un robot mientras construye simultáneamente un mapa.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-2-pose-graph-slam"></a>

## 6.2. Pose Graph SLAM

> **Estado:** apartado preparado para su desarrollo.

Modelará las poses como nodos y las mediciones relativas como aristas sujetas a optimización.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-3-loop-closure-o-cierre-de-bucle"></a>

## 6.3. Loop closure o cierre de bucle

> **Estado:** apartado preparado para su desarrollo.

Explicará cómo reconocer lugares revisitados y corregir la deriva acumulada.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-4-landmarks-en-slam"></a>

## 6.4. Landmarks en SLAM

> **Estado:** apartado preparado para su desarrollo.

Añadirá puntos de referencia del entorno y sus observaciones al grafo de estimación.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-5-error-de-observacion-pose-landmark"></a>

## 6.5. Error de observación pose-landmark

> **Estado:** apartado preparado para su desarrollo.

Formulará el residuo entre una observación real y la predicción obtenida desde una pose y un landmark.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-6-asociacion-de-datos"></a>

## 6.6. Asociación de datos

> **Estado:** apartado preparado para su desarrollo.

Estudiará cómo decidir qué observaciones corresponden al mismo elemento del entorno.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-7-funciones-robustas"></a>

## 6.7. Funciones robustas

> **Estado:** apartado preparado para su desarrollo.

Introducirá mecanismos para reducir el efecto de medidas erróneas y asociaciones incorrectas.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="6-8-slam-multi-robot"></a>

## 6.8. SLAM multi-robot

> **Estado:** apartado preparado para su desarrollo.

Tratará la relación y fusión de trayectorias, mapas y restricciones procedentes de varios robots.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="7-herramientas-ejercicios-y-proyecto-final"></a>

# 7. Herramientas, ejercicios y proyecto final

> **Estado:** apartado preparado para su desarrollo.

Recursos prácticos para implementar, visualizar y experimentar con algoritmos y optimización de grafos.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="7-1-librerias-y-herramientas-de-optimizacion-de-grafos"></a>

## 7.1. Librerías y herramientas de optimización de grafos

> **Estado:** apartado preparado para su desarrollo.

Recopilará librerías de Python, ROS2 y herramientas especializadas para grafos y Graph SLAM.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="7-2-ejemplos-visuales-y-ejercicios-basicos"></a>

## 7.2. Ejemplos visuales y ejercicios básicos

> **Estado:** apartado preparado para su desarrollo.

Incluirá ejercicios progresivos, figuras, animaciones y comprobaciones de resultados.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="7-3-proyecto-final-graph-slam-2d-guiado"></a>

## 7.3. Proyecto final: Graph SLAM 2D guiado

> **Estado:** apartado preparado para su desarrollo.

Integrará representación, errores, optimización y visualización en una práctica completa.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="8-resumen-codigos-y-conexiones"></a>

# 8. Resumen, códigos y conexiones

> **Estado:** apartado preparado para su desarrollo.

Cierre de la hoja con ideas principales, recursos desarrollados y relaciones con otras disciplinas.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="8-1-ideas-principales"></a>

## 8.1. Ideas principales

> **Estado:** apartado preparado para su desarrollo.

Sintetizará los conceptos matemáticos, algorítmicos y robóticos más importantes de la hoja.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="8-2-tabla-de-codigos-y-demos"></a>

## 8.2. Tabla de códigos y demos

> **Estado:** apartado preparado para su desarrollo.

Reunirá los scripts, imágenes, vídeos y demostraciones asociados a cada apartado.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="8-3-conexiones-con-otras-paginas"></a>

## 8.3. Conexiones con otras páginas

> **Estado:** apartado preparado para su desarrollo.

Enlazará esta hoja con matrices, optimización, ROS2, Gazebo, OpenCV, SLAM y otras páginas relacionadas.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

<a id="8-4-posibles-relaciones-con-otras-disciplinas"></a>

## 8.4. Posibles relaciones con otras disciplinas

> **Estado:** apartado preparado para su desarrollo.

Señalará conexiones con informática, control, visión, inteligencia artificial, redes y sistemas distribuidos.

[⬆️ Volver al índice de Grafos (3)](#indice-grafos-3)

---

---

## ⬅️ Volver a las páginas anteriores

[Volver a la página 2 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))

[Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

También puedes regresar directamente a:

- [Índice de Grafos (3)](#indice-grafos-3)
- [Índice de Grafos (2)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#indice-grafos-2)
- [Índice general de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice-grafos)