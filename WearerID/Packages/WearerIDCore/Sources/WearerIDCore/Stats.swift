import Foundation

/// 小型统计工具。
public enum Stats {
    /// 中位数；空数组返回 NaN。
    public static func median(_ values: [Double]) -> Double {
        quantile(values, 0.5)
    }

    /// 线性插值分位数（与 numpy 默认的 `linear` 方法一致）；空数组返回 NaN。
    public static func quantile(_ values: [Double], _ q: Double) -> Double {
        guard !values.isEmpty else { return .nan }
        let sorted = values.sorted()
        let position = q * Double(sorted.count - 1)
        let lower = Int(position.rounded(.down))
        let upper = min(lower + 1, sorted.count - 1)
        let fraction = position - Double(lower)
        return sorted[lower] + (sorted[upper] - sorted[lower]) * fraction
    }

    /// 四分位距。
    public static func iqr(_ values: [Double]) -> Double {
        quantile(values, 0.75) - quantile(values, 0.25)
    }

    /// 样本标准差（n − 1）；少于 2 个值时返回 0。
    public static func standardDeviation(_ values: [Double]) -> Double {
        guard values.count >= 2 else { return 0 }
        let mean = values.reduce(0, +) / Double(values.count)
        let ss = values.reduce(0) { $0 + ($1 - mean) * ($1 - mean) }
        return (ss / Double(values.count - 1)).squareRoot()
    }
}
