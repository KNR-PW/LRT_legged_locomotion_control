#!/usr/bin/env python3

# Copyright (c) 2026, Bartłomiej Krajewski
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.

# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.

# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <http://www.gnu.org/licenses/>.

# Authors: Bartłomiej Krajewski (https://github.com/BartlomiejK2)

"""
Compares two settings in the same episodes of evaluate_random_actions (EPISODE lines of its logs):

  compare_evaluations.py --a a_seed_1.log a_seed_3.log --b b_seed_1.log b_seed_3.log

Episodes are paired by their seed and index: the start place, robot, commands, pushes and noise are the same, so
the logs need the same seeds, numbers of episodes and random actions. Prints:
 - episodes that ended early with every setting, the difference with its standard error and the exact McNemar test
   (only episodes that ended early with one of the settings tell which one is better),
 - the same for every start place,
 - probable causes of the falls with both settings.
A difference below about 2 standard errors is not distinguishable from chance.
"""

import argparse
import csv
import math
import sys


def load(files):
    """Episodes of the logs by (seed, episode)"""
    episodes = {}
    for name in files:
        columns = None
        with open(name, encoding="utf-8", errors="replace") as file:
            for line in file:
                # Text of other libraries without the end of the line can be in front of EPISODE
                start = line.find("EPISODE ")
                if start < 0:
                    continue
                values = next(csv.reader([line[start + len("EPISODE "):].rstrip("\n")]))
                if columns is None:
                    columns = values
                    continue
                if len(values) != len(columns):
                    raise ValueError("{}: wrong EPISODE line: {}".format(name, line.strip()))
                episode = dict(zip(columns, values))
                key = (int(episode["seed"]), int(episode["episode"]))
                if key in episodes:
                    raise ValueError("{}: episode {} of seed {} is given twice".format(name, key[1], key[0]))
                episode["terminated"] = episode["terminated"] == "1"
                episode["decisions"] = int(episode["decisions"])
                episodes[key] = episode
        if columns is None:
            raise ValueError("{}: no EPISODE lines (log of an older program?)".format(name))
    return episodes


def mcnemar(first, second):
    """Two-sided exact p-value of the numbers of pairs that ended early with only one of the settings"""
    number = first + second
    if number == 0:
        return 1.0
    tail = sum(math.comb(number, i) for i in range(min(first, second) + 1)) / 2 ** number
    return min(1.0, 2.0 * tail)


def compare(pairs):
    """Text with the comparison of (a, b) pairs of episodes"""
    number = len(pairs)
    ended_a = sum(a["terminated"] for a, _ in pairs)
    ended_b = sum(b["terminated"] for _, b in pairs)
    only_a = sum(a["terminated"] and not b["terminated"] for a, b in pairs)
    only_b = sum(b["terminated"] and not a["terminated"] for a, b in pairs)
    difference = (only_b - only_a) / number
    error = math.sqrt(max(0.0, (only_a + only_b) / number - difference ** 2) / number)
    return "{:5d} {:6.1f} % {:6.1f} % {:+7.1f} +- {:4.1f} {:7d} {:7d} {:8.3f}".format(
        number, 100.0 * ended_a / number, 100.0 * ended_b / number, 100.0 * difference, 100.0 * error, only_a,
        only_b, mcnemar(only_a, only_b))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--a", nargs="+", required=True, help="logs of the first setting")
    parser.add_argument("--b", nargs="+", required=True, help="logs of the second setting")
    arguments = parser.parse_args()
    try:
        episodes_a = load(arguments.a)
        episodes_b = load(arguments.b)
    except (OSError, ValueError) as error:
        sys.exit("Error: {}".format(error))

    keys = sorted(set(episodes_a) & set(episodes_b))
    if not keys:
        sys.exit("Error: no common episodes (seed, episode)")
    without_pair = len(set(episodes_a) ^ set(episodes_b))
    if without_pair > 0:
        print("Warning: {} episodes only in one of the settings are not used".format(without_pair))
    pairs = [(episodes_a[key], episodes_b[key]) for key in keys]
    if any(a["start_place"] != b["start_place"] for a, b in pairs):
        sys.exit("Error: episodes with the same seed and index have other start places (another scene or program)")

    places = sorted({a["start_place"] for a, _ in pairs})
    width = max(len(name) for name in places + ["start place"])
    print("{:{}} {:>5} {:>8} {:>8} {:>15} {:>7} {:>7} {:>8}".format(
        "Ended early", width, "pairs", "A", "B", "B - A", "only A", "only B", "p"))
    print("{:{}} {}".format("all", width, compare(pairs)))
    for place in places:
        print("{:{}} {}".format(place, width, compare([pair for pair in pairs if pair[0]["start_place"] == place])))

    decisions = [b["decisions"] - a["decisions"] for a, b in pairs]
    mean = sum(decisions) / len(decisions)
    variance = sum((value - mean) ** 2 for value in decisions) / max(1, len(decisions) - 1)
    print("\nDecisions of an episode, A: {:.1f}, B: {:.1f}, B - A: {:+.1f} +- {:.1f}".format(
        sum(a["decisions"] for a, _ in pairs) / len(pairs), sum(b["decisions"] for _, b in pairs) / len(pairs), mean,
        math.sqrt(variance / len(decisions))))

    causes = {}
    for index in range(2):
        for pair in pairs:
            if pair[index]["terminated"]:
                counts = causes.setdefault(pair[index]["cause"], [0, 0])
                counts[index] += 1
    print("\nFalls by the probable cause {:>47} {:>5} {:>6}".format("A", "B", "B - A"))
    for cause, (number_a, number_b) in sorted(causes.items(), key=lambda item: -sum(item[1])):
        print("{:75} {:5d} {:5d} {:+6d}".format(cause, number_a, number_b, number_b - number_a))


if __name__ == "__main__":
    main()
