using System;

namespace Voidwright.Core
{
    /// <summary>
    /// Reconstructs the wheel cylinder used by Space Engineers' wheel-placement
    /// collision query from the installed block definition.
    /// </summary>
    public sealed class WheelPlacementColliderProfile
    {
        public double RadiusMeters;
        public double HalfWidthMeters;
        public double CenterOffsetAlongWheelUpMeters;
    }

    public static class WheelPlacementColliderPolicy
    {
        public sealed class CenterPoint
        {
            public double X;
            public double Y;
            public double Z;
        }

        public static bool TryBuildCenter(double originX, double originY, double originZ,
            double upX, double upY, double upZ, double offsetMeters, out CenterPoint center)
        {
            center = null;
            var upLength = Math.Sqrt(upX * upX + upY * upY + upZ * upZ);
            if (!Finite(originX) || !Finite(originY) || !Finite(originZ) ||
                !Finite(upLength) || upLength < 0.5 || upLength > 1.5 ||
                !Finite(offsetMeters) || Math.Abs(offsetMeters) > 2.0)
                return false;
            center = new CenterPoint
            {
                X = originX + upX / upLength * offsetMeters,
                Y = originY + upY / upLength * offsetMeters,
                Z = originZ + upZ / upLength * offsetMeters
            };
            return Finite(center.X) && Finite(center.Y) && Finite(center.Z);
        }

        /// <summary>
        /// Resolves wheel geometry from exact installed small off-road definitions
        /// audited for W. Runtime code should prefer the live definition fields;
        /// this table keeps offline regressions pinned to the reviewed definitions.
        /// </summary>
        public static bool TryBuildKnownSmallOffroadWheel(string subtypeName,
            double gridSizeMeters, out WheelPlacementColliderProfile profile)
        {
            profile = null;
            int sizeX;
            int sizeY;
            int sizeZ;
            double diameter;
            double height;
            double offset;
            switch (subtypeName)
            {
                case "OffroadSmallRealWheel2x2":
                    sizeX = 2; sizeY = 1; sizeZ = 2;
                    diameter = 0.9; height = 0.85; offset = 0.27;
                    break;
                case "OffroadSmallRealWheel2x2Mirrored":
                    sizeX = 2; sizeY = 1; sizeZ = 2;
                    diameter = 0.9; height = 0.85; offset = 0.387;
                    break;
                case "OffroadSmallRealWheel":
                case "OffroadSmallRealWheelmirrored":
                    sizeX = 3; sizeY = 1; sizeZ = 3;
                    diameter = 0.9; height = 1.25; offset = 0.22;
                    break;
                default:
                    return false;
            }

            return TryBuild(gridSizeMeters, sizeX, sizeY, sizeZ, diameter,
                height, offset, out profile);
        }

        public static bool TryBuild(double gridSizeMeters, int sizeX, int sizeY, int sizeZ,
            double colliderDiameter, double colliderHeight, double colliderOffset,
            out WheelPlacementColliderProfile profile)
        {
            profile = null;
            if (!Finite(gridSizeMeters) || gridSizeMeters <= 0 || sizeX <= 0 || sizeY <= 0 || sizeZ <= 0 ||
                !Finite(colliderDiameter) || colliderDiameter <= 0 || colliderDiameter > 2 ||
                !Finite(colliderHeight) || colliderHeight <= 0 || colliderHeight > 1.25 ||
                !Finite(colliderOffset) || colliderOffset < 0 || colliderOffset > 1)
                return false;

            // Mirrors MyCubeGrid.GetCylynderColliderForWheels in the installed
            // game: radius spans the larger X/Z block dimension; cylinder axis
            // follows the attached wheel grid's Up axis.
            var radius = (gridSizeMeters * 0.5) * Math.Max(sizeX, sizeZ) * colliderDiameter;
            var fullBlockAxis = gridSizeMeters * sizeY;
            var cylinderHeight = fullBlockAxis * colliderHeight;
            var cylinderStart = fullBlockAxis * (-0.5 + colliderOffset);
            var centerOffset = cylinderStart + cylinderHeight * 0.5;
            // The installed SmallRealWheel 3x3 definitions use ColliderHeight=1.25.
            // Keen's wheel-placement routine applies that multiplier directly, so
            // the resulting cylinder may extend beyond one block-axis length.
            if (!Finite(radius) || radius <= 0 || !Finite(cylinderHeight) || cylinderHeight <= 0 ||
                cylinderHeight > fullBlockAxis * 1.25 + 1e-9 || !Finite(centerOffset) ||
                Math.Abs(centerOffset) > fullBlockAxis * 1.25 + 1e-9)
                return false;

            profile = new WheelPlacementColliderProfile
            {
                RadiusMeters = radius,
                HalfWidthMeters = cylinderHeight * 0.5,
                CenterOffsetAlongWheelUpMeters = centerOffset
            };
            return true;
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
