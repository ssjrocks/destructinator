// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructProps.h"

#define LOCTEXT_NAMESPACE "DestructProps"

// Masses from volume and density:
//  - concrete 2 400 kg/m3 plain, 2 500 kg/m3 reinforced (EN 1991-1-1 Table A.1: 24 and 25 kN/m3);
//  - structural steel 7 850 kg/m3 (EN 1993-1-1 3.2.6);
//  - C24 softwood, mean density 420 kg/m3 (EN 338 Table 1);
//  - a pallet of 500 solid clay bricks, 215 x 102.5 x 65 mm at about 2.3 kg each, and a 25 kg pallet.
TConstArrayView<FDestructProp> DestructProps() {
    static const TArray<FDestructProp> Props = {
        {LOCTEXT("Cube", "Concrete block"), LOCTEXT("CubeNote", "1 m cube of plain concrete"), FVector(1.0, 1.0, 1.0), 2400.0,
         {0.35f, 0.34f, 0.32f, 0.f, 0.85f}},
        {LOCTEXT("Slab", "Precast floor slab"), LOCTEXT("SlabNote", "3 x 1.2 m, 200 mm reinforced concrete"), FVector(3.0, 1.2, 0.2),
         1800.0, {0.40f, 0.39f, 0.37f, 0.f, 0.8f}},
        {LOCTEXT("Plate", "Steel plate"), LOCTEXT("PlateNote", "2.4 x 1.2 m, 25 mm thick"), FVector(2.4, 1.2, 0.025), 565.2,
         {0.12f, 0.12f, 0.13f, 0.5f, 0.6f}},
        {LOCTEXT("Beam", "Timber beam"), LOCTEXT("BeamNote", "4.8 m of 200 x 200 mm softwood"), FVector(4.8, 0.2, 0.2), 80.6,
         {0.32f, 0.20f, 0.10f, 0.f, 0.7f}},
        {LOCTEXT("Bricks", "Pallet of bricks"), LOCTEXT("BricksNote", "500 clay bricks, 1 x 1 x 0.8 m"), FVector(1.0, 1.0, 0.8), 1175.0,
         {0.35f, 0.12f, 0.07f, 0.f, 0.9f}},
    };
    return Props;
}

#undef LOCTEXT_NAMESPACE
