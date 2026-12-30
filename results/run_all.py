"""Rebuild walks.csv, summary.md and the figures: python results/run_all.py"""
import analyse
import figures
import make_walks
import sample_size


def main():
    print("wrote %d walks to walks.csv" % len(make_walks.write()))
    analyse.main()
    sample_size.main()
    figures.main()


if __name__ == "__main__":
    main()
