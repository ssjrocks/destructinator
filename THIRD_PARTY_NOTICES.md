# Third-party notices

Destructinator's own code is under the GNU GPL 3.0 or later with an additional permission to link with
Unreal Engine (LICENSE, LICENSE-EXCEPTION.md). It uses:

| Component | Where | Licence |
|---|---|---|
| Unreal Engine 5.9 | the whole game (not in this repository) | Unreal Engine EULA. Unreal® is a trademark or registered trademark of Epic Games, Inc. in the United States of America and elsewhere. Unreal® Engine, Copyright 1998–2026, Epic Games, Inc. All rights reserved. |
| Eigen 3.4 | DestructCore (headers, not in this repository) | Mozilla Public License 2.0, https://eigen.tuxfamily.org |
| Jolt Physics 5.7.0 | DestructCore, debris rigid bodies (`Source/DestructCore/Private/ThirdParty/JoltPhysics`, its LICENSE there) | MIT, Copyright 2021 Jorrit Rouwe, https://github.com/jrouwe/JoltPhysics |
| libcurl, zlib, OpenSSL | crash and problem reports, through Unreal Engine's own copies | curl licence (MIT style), zlib licence, Apache 2.0; licence texts ship with Unreal Engine (Engine/Source/ThirdParty) |
| app-reports client | Source/DestructReports/Private/appreports.* | by this project's author, from github.com/ssjrocks/app-reports |

Engine content used by the game: `/Engine/BasicShapes/Cube` (Epic Games, under the Unreal Engine EULA), and the
Roboto font the menus and HUD are drawn in (Google, Apache 2.0; it comes with the engine's Slate).

Art and data: see docs/ASSETS.md. Map data, when maps arrive: © OpenStreetMap contributors (ODbL) and NYC Open
Data (their terms).
