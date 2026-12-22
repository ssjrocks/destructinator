# C4: cutting, breaching and blast

What a charge does when it goes off, in the order the game works it out (`ADestructCharacter::Detonate`). The
formulas are in `Source/DestructCore/Public/Physics/Blast.h` and `Source/DestructGame/Private/DestructTools.cpp`;
the tests in `core/tests/BlastTests.cpp`.

## 1. The charge

C4 comes in 0.57 kg blocks (the US M112, 1.25 lb). Blocks placed within 50 cm of each other go off as one charge.
C4 is 1.34 times as strong as TNT (US Army FM 3-34.214). A charge against a surface acts on the open side like a
charge 1.8 times as heavy in free air: the half of the blast that would have gone into the surface is reflected
back out (UFC 3-340-02, surface bursts). So a block on a wall blasts the air like 0.57 x 1.34 x 1.8 = 1.37 kg of
TNT.

## 2. Cutting what it is on

Each member a block is placed on loses the share of its section that the charge's mass is of a full cut's. The
full cut follows the US Army's demolition formulas (FM 3-34.214):

| Material | Charge for a full cut (lb of TNT) |
|---|---|
| Steel | P = 3/8 A, A the section in in² |
| Timber | P = D² / 40, D its depth in inches |
| Concrete | P = R³ K C: R the breaching radius in ft (the member's depth, at least 1 ft), K = 0.7 for reinforced concrete, C = 1.8 untamped |
| Brickwork | the same with K = 0.35, one charge for every breach width (2 R) along the piece of wall |

A member cut through is gone; one cut partly keeps the rest of its section (and is drawn notched where the charge
was, see game.md).

## 3. The breach

In brick and concrete the charge also breaks out a hole: the breach radius the charge reaches by the same formula,
R = (P / (K C))^(1/3). Members of brick or concrete whose surface is within that radius lose a share of their section
that falls off as the cube of the distance, (1 - d / R)³, since the charge a breach needs goes as the cube of its
radius. Steel and timber round the charge are not breached.

What is cut through inside the breach doesn't drop as one piece: it comes away as fragments about 25 cm across, and
those within the breach radius are thrown out. Each fragment is driven by its share of the charge, the part of the
half-space in front of the charge it fills as seen from the charge, A / (2 pi r²), at most a half; its speed is then
Gurney's open-faced sandwich (sqrt(2E) = 2710 m/s for C4) for that charge and the fragment's mass. Heavy fragments
together then take about sqrt(3)/2 x 2710 N s of push for each kg of charge, however finely the breach is cut up;
the test checks that within 1 %. Gurney leaves no energy for breaking the material, so this is an upper bound.

## 4. The blast wave

The air blast reaches everything within 20 m per kg^(1/3) of TNT (beyond that it gives about 9 Pa s for 1 kg, which
moves nothing worth stepping):

- **Overpressure and impulse**: Kinney & Graham's curves (Explosive Shocks in Air, 1985) for the peak side-on
  overpressure and the positive phase's impulse, by scaled distance r / W^(1/3). Inside 0.15 m per kg^(1/3) (the
  fireball) the curves don't hold and distances are taken as at least that.
- **On a face**: the shock reflects off a face facing it, 2 times the incident pressure for a weak shock up to 8
  for a strong one (Rankine-Hugoniot for air); the impulse is taken to reflect the same. Once the wave has wrapped
  round a body, the incident impulse on its back pushes the other way: the net push is (reflection - 1) times the
  incident impulse.
- **Frames**: each member is sampled about every 25 cm along its length; each piece shows its section's outline to
  the charge and its push is shared between the member's two nodes. Each floor slab is sampled at 4 x 4 points,
  pushed along its normal.
- **Debris**: each piece in reach gets the push on the area its box shows to the charge (`boxFacingArea`). The
  breach's fragments are left out: they have been thrown already.
- **The player**: about 0.7 m² and 80 kg, launched away from the charge (at most 30 m/s); the view shakes with the
  overpressure that reaches it (a few cm at 10 kPa).

## 5. Fire, smoke and dust

`ADestructEffects` draws the flash, fireball, embers, smoke and dust as instanced spheres (no particle systems: one
draw for each kind). Their brightness is physical, in cd/m², because the scene's exposure is set by a sun of about
75 000 lux, under which a lit wall is about 10 000 cd/m²: the fireball's core is 200 000, its outer blobs 60 000,
embers and sparks 50 000. The flash is a point light of 3 million cd per kg^(2/3) of TNT, 40 m per kg^(1/3) in
reach, for 0.12 s. The fireball is about 1 m per kg^(1/3) across; the smoke fades in after it so it doesn't hide
it, and the dust takes the colour of what was breached.

## Checked

In `tools/scripts/c4_walkup.txt`, two blocks (1.14 kg) on a front pier of the brick walk-up: the pier is cut
through, 28 fragments are thrown from a 0.53 m breach, 82 pieces of debris are pushed and the buildings take
48 000 N s; the wall above arches over the hole and the building comes to rest. In `tools/scripts/tools.txt`, five
blocks (2.85 kg, 2.3 kg needed) on a 300 x 300 x 10 mm steel box column cut it with no breach; the frame redistributes
over the missing corner and comes to rest.
